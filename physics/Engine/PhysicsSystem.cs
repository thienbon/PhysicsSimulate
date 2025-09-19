using System;
using System.Collections.Generic;
using physics.Engine.Classes;
using physics.Engine.Objects;
using physics.Engine.Helpers;
using physics.Engine.Shapes;
using physics.Engine.Constraints;
using physics.Engine.Shaders;
using System.Numerics;

namespace physics.Engine
{
    public class PhysicsSystem
    {
        #region Public Properties

        public float GravityScale = 30F;
        public Vector2 Gravity { get; set; }
        public float Friction { get; set; }

        // Set this to roughly your average AABB size – adjust as needed.
        public float SpatialHashCellSize { get; set; } = 10F;

        // Sleep / Wake thresholds
        public static float WakeImpulseThreshold { get; private set; } = 4.0f;
        public static float LinearSleepThreshold { get; set; } = 0.05f;
        public static float AngularSleepThreshold { get; set; } = 0.1f;
        public static float SleepTimeThreshold { get; set; } = 0.9f;

        public bool EnableGlobalGravity { get; set; } = true;
        public bool EnablePointGravity { get; set; } = true;
        
        // Aerodynamics demonstration
        public Vector2 Wind { get; set; } = Vector2.Zero;
        public float DragCoefficient { get; set; } = 0.01f; // Adjust as needed for demonstration
        public float AirDensity { get; set; } = 1.2f; // Approximate air density in kg/m³
        public bool EnableAerodynamics { get; set; } = true;

        #endregion

        #region Local Declarations
        public const float FPS = 144;
        private const float _dt = 1 / FPS;
        private const int PHYSICS_ITERATIONS = 8;
        private double accumulator = 0;

        public static PhysicsObject ActiveObject;
        private static readonly List<SFMLShader> ListShaders = new List<SFMLShader>();
        private static readonly List<CollisionPair> ListCollisionPairs = new List<CollisionPair>();
        public static readonly List<PhysicsObject> ListGravityObjects = new List<PhysicsObject>();
        public static readonly List<PhysicsObject> ListStaticObjects = new List<PhysicsObject>();
        private readonly ManifoldPool _manifoldPool = new ManifoldPool();
        public List<Constraint> Constraints = new List<Constraint>();

        internal IEnumerable<PhysicsObject> GetMoveableObjects()
        {
            for (int i = ListStaticObjects.Count - 1; i >= 0; i--)
            {
                var obj = ListStaticObjects[i];
                if (!obj.Locked && obj.Mass < 1000000)
                {
                    yield return obj;
                }
            }
        }

        internal void SetVelocity(PhysicsObject physicsObject, Vector2 velocity)
        {
            physicsObject.Velocity = velocity;
        }

        public static readonly Queue<PhysicsObject> RemovalQueue = new Queue<PhysicsObject>();

        #endregion

        #region Reusable Broadphase Fields

        // These fields are now allocated once and reused every tick.
        private readonly Dictionary<(int, int), List<PhysicsObject>> _spatialHash = new Dictionary<(int, int), List<PhysicsObject>>();
        private readonly HashSet<(PhysicsObject, PhysicsObject)> _pairSet =
            new HashSet<(PhysicsObject, PhysicsObject)>(new PhysicsObjectPairComparer());

        #endregion

        #region Constructors

        public PhysicsSystem()
        {
            Gravity = new Vector2 { X = 0, Y = 10F * GravityScale };
            Friction = 1F;
        }

        #endregion

        #region Public Methods

        public static PhysicsObject CreateStaticCircle(Vector2 loc, int radius, float restitution, bool locked, SFMLShader shader)
        {
            // Create the circle shape using the given radius.
            IShape shape = new CirclePhysShape(radius);
            // For a circle, the center is the provided location.
            var obj = new PhysicsObject(shape, loc, restitution, locked, shader, canRotate: true);
            ListStaticObjects.Add(obj);
            return obj;
        }

        public static PhysicsObject CreateStaticBox(Vector2 start, Vector2 end, bool locked, SFMLShader shader, float mass)
        {
            // Ensure start and end define the correct bounds.
            var min = new Vector2(Math.Min(start.X, end.X), Math.Min(start.Y, end.Y));
            var max = new Vector2(Math.Max(start.X, end.X), Math.Max(start.Y, end.Y));

            // Compute width and height.
            float width = max.X - min.X;
            float height = max.Y - min.Y;
            // Calculate the center from the corrected bounds.
            var center = new Vector2((min.X + max.X) / 2f, (min.Y + max.Y) / 2f);

            // Create a box shape with the computed dimensions.
            IShape shape = new BoxPhysShape(width, height);
            var obj = new PhysicsObject(shape, center, 0.2f, locked, shader, mass);
            ListStaticObjects.Add(obj);
            return obj;
        }

        public static PhysicsObject CreateStaticBox2(Vector2 start, Vector2 end, bool locked, SFMLShader shader, float mass)
        {
            // Compute the corrected bounding box.
            var min = new Vector2(Math.Min(start.X, end.X), Math.Min(start.Y, end.Y));
            var max = new Vector2(Math.Max(start.X, end.X), Math.Max(start.Y, end.Y));

            // Compute width and height.
            float width = max.X - min.X;
            float height = max.Y - min.Y;
            // Compute the center.
            var center = new Vector2((min.X + max.X) / 2f, (min.Y + max.Y) / 2f);

            // Create the box shape.
            IShape shape = new BoxPhysShape(width, height);
            var obj = new PhysicsObject(shape, center, 0.2f, locked, shader, mass, canRotate: true);
            obj.Friction = 0.8f;
            ListStaticObjects.Add(obj);
            return obj;
        }

        public static PhysicsObject CreatePolygon(Vector2 origin, Vector2[] points, SFMLShader shader, bool locked = false, bool canRotate = true)
        {
            // Create the polygon shape.
            IShape shape = new PolygonPhysShape(points);
            var obj = new PhysicsObject(shape, origin, 0.2f, locked, shader, canRotate: canRotate);
            obj.Friction = 0.8f;
            ListStaticObjects.Add(obj);
            return obj;
        }


        public bool ActivateAtPoint(Vector2 p)
        {
            ActiveObject = CheckObjectAtPoint(p);

            if (ActiveObject == null)
            {
                ActiveObject = null;
                return false;
            }

            if (ActiveObject.Sleeping)
            {
                ActiveObject.Wake();
            }

            return true;
        }

        public void AddVelocityToActive(Vector2 velocityDelta)
        {
            if (ActiveObject == null || ActiveObject.Mass >= 1000000)
            {
                return;
            }

            ActiveObject.Velocity += velocityDelta;
        }

        public void SetVelocityOfActive(Vector2 velocityDelta)
        {
            if (ActiveObject == null || ActiveObject.Mass >= 1000000)
            {
                return;
            }

            ActiveObject.Velocity = velocityDelta;
        }

        public void FreezeStaticObjects()
        {
            foreach (var physicsObject in ListStaticObjects)
            {
                physicsObject.Velocity = new Vector2 { X = 0, Y = 0 };
            }
        }

        public Vector2 GetActiveObjectCenter()
        {
            if (ActiveObject == null)
            {
                return new Vector2();
            }

            return ActiveObject.Center;
        }

        public void MoveActiveTowardsPoint(Vector2 point)
        {
            if (ActiveObject == null)
            {
                return;
            }

            var delta = ActiveObject.Center - point;
            AddVelocityToActive(-delta / 10000);
        }

        public void HoldActiveAtPoint(Vector2 point)
        {
            if (ActiveObject == null)
            {
                return;
            }
            var delta = ActiveObject.Center - point;
            SetVelocityOfActive(-delta * 10);
        }

        public void ReleaseActiveObject()
        {
            ActiveObject = null;
        }

        public void RemoveActiveObject()
        {
            if (ListGravityObjects.Contains(ActiveObject))
            {
                ListGravityObjects.Remove(ActiveObject);
            }

            // Add to removal queue for proper removal
            RemovalQueue.Enqueue(ActiveObject);
            ActiveObject = null;
        }

        public void RemoveAllMoveableObjects()
        {
            foreach (PhysicsObject obj in GetMoveableObjects())
            {
                RemovalQueue.Enqueue(obj);
            }
        }

        public void Tick(double elapsedTime)
        {
            accumulator += elapsedTime;

            // Avoid accumulator spiral of death by clamping
            if (accumulator > 0.1f)
                accumulator = 0.1f;

            while (accumulator > _dt)
            {
                BroadPhase_GeneratePairs();
                UpdatePhysics(_dt);
                ProcessRemovalQueue();
                accumulator -= _dt;
            }
        }

        public void ToggleGlobalGravity()
        {
            EnableGlobalGravity = !EnableGlobalGravity;
        }

        public void TogglePointGravity()
        {
            EnablePointGravity = !EnablePointGravity;
        }

        public void ToggleAerodynamics()

        {

            EnableAerodynamics = !EnableAerodynamics;

            // ADDED: Set wind velocity when enabling aerodynamics (blow from left to right)

            if (EnableAerodynamics)

            {

                Wind = new Vector2(400f, 0f); // ADDED: Increased wind speed for stronger push to right wall (adjust based on testing)

                DragCoefficient = 1f; // ADDED: Increased drag coefficient for stronger effect

            }

            else

            {

                Wind = Vector2.Zero; // ADDED: Reset wind when disabling

                DragCoefficient = 0.01f; // ADDED: Reset to default

            }

        }
        #endregion

        #region Private Methods
        public struct RaycastHit
        {
            public PhysicsObject Object;
            public Vector2 Point;
            public Vector2 Normal;
            public float Distance;
        }

        /// <summary>
        /// Casts a ray into the world and returns the closest hit, if any.
        /// start: ray origin; direction must be normalized; length: max distance
        /// layer: uses spatial hash broad-phase for acceleration
        /// </summary>
        public bool Raycast(Vector2 start, Vector2 direction, float length, out RaycastHit hit)
        {
            hit = default;
            float closest = float.MaxValue;

            // Compute AABB of ray segment for broad-phase query
            Vector2 end = start + direction * length;
            var min = new Vector2(MathF.Min(start.X, end.X), MathF.Min(start.Y, end.Y));
            var max = new Vector2(MathF.Max(start.X, end.X), MathF.Max(start.Y, end.Y));

            float cellSize = SpatialHashCellSize;
            int minX = (int)Math.Floor(min.X / cellSize);
            int minY = (int)Math.Floor(min.Y / cellSize);
            int maxX = (int)Math.Floor(max.X / cellSize);
            int maxY = (int)Math.Floor(max.Y / cellSize);

            // Temporary set to prevent duplicate tests
            var tested = new HashSet<PhysicsObject>();

            for (int x = minX; x <= maxX; x++)
            {
                for (int y = minY; y <= maxY; y++)
                {
                    var key = (x, y);
                    if (_spatialHash.TryGetValue(key, out List<PhysicsObject> cellList))
                    {
                        foreach (var obj in cellList)
                        {
                            if (tested.Contains(obj))
                                continue;
                            tested.Add(obj);

                            // Broad-phase: test ray vs object AABB
                            if (!CollisionHelpers.RayAabb(start, direction, length, obj.Aabb, out float tAabb))
                                continue;

                            // Narrow-phase by shape
                            float t;
                            Vector2 n;
                            bool shapeHit = false;
                            switch (obj.Shape.ShapeType)
                            {
                                case ShapeTypeEnum.Circle:
                                    var circle = (CirclePhysShape)obj.Shape;
                                    shapeHit = CollisionHelpers.RayCircle(start, direction, length, obj.Center, circle.Radius, out t);
                                    n = t < float.MaxValue ? Vector2.Normalize((start + direction * t) - obj.Center) : Vector2.UnitX;
                                    break;
                                case ShapeTypeEnum.Box:
                                case ShapeTypeEnum.Polygon:
                                    var verts = obj.Shape.GetTransformedVertices(obj.Center, obj.Angle);
                                    shapeHit = CollisionHelpers.RayPolygon(start, direction, length, verts, out t, out n);
                                    break;
                                default:
                                    t = float.MaxValue; n = Vector2.UnitX; shapeHit = false; break;
                            }

                            if (shapeHit && t < closest)
                            {
                                closest = t;
                                hit = new RaycastHit
                                {
                                    Object = obj,
                                    Point = start + direction * t,
                                    Normal = n,
                                    Distance = t
                                };
                            }
                        }
                    }
                }
            }

            return closest < float.MaxValue;
        }

        /// <summary>
        /// Circle query: returns all objects whose AABB intersects the circle, with optional narrow-phase check.
        /// </summary>
        public List<PhysicsObject> QueryCircle(Vector2 center, float radius, bool narrowPhase = false)
        {
            var results = new List<PhysicsObject>();

            float cellSize = SpatialHashCellSize;
            var min = new Vector2(center.X - radius, center.Y - radius);
            var max = new Vector2(center.X + radius, center.Y + radius);
            int minX = (int)Math.Floor(min.X / cellSize);
            int minY = (int)Math.Floor(min.Y / cellSize);
            int maxX = (int)Math.Floor(max.X / cellSize);
            int maxY = (int)Math.Floor(max.Y / cellSize);

            var tested = new HashSet<PhysicsObject>();
            for (int x = minX; x <= maxX; x++)
                for (int y = minY; y <= maxY; y++)
                {
                    var key = (x, y);
                    if (_spatialHash.TryGetValue(key, out List<PhysicsObject> cellList))
                    {
                        foreach (var obj in cellList)
                        {
                            if (!tested.Add(obj)) continue;
                            // Broad-phase AABB vs circle
                            if (!AabbIntersectsCircle(obj.Aabb, center, radius)) continue;
                            if (!narrowPhase || ShapeIntersectsCircle(obj, center, radius))
                                results.Add(obj);
                        }
                    }
                }
            return results;
        }

        /// <summary>
        /// AABB query: returns all objects overlapping the given box (world space).
        /// </summary>
        public List<PhysicsObject> QueryAabb(Vector2 min, Vector2 max)
        {
            var results = new List<PhysicsObject>();
            float cellSize = SpatialHashCellSize;
            int minX = (int)Math.Floor(min.X / cellSize);
            int minY = (int)Math.Floor(min.Y / cellSize);
            int maxX = (int)Math.Floor(max.X / cellSize);
            int maxY = (int)Math.Floor(max.Y / cellSize);
            var tested = new HashSet<PhysicsObject>();
            for (int x = minX; x <= maxX; x++)
                for (int y = minY; y <= maxY; y++)
                {
                    var key = (x, y);
                    if (_spatialHash.TryGetValue(key, out List<PhysicsObject> cellList))
                    {
                        foreach (var obj in cellList)
                        {
                            if (!tested.Add(obj)) continue;
                            if (AabbOverlaps(obj.Aabb, min, max))
                                results.Add(obj);
                        }
                    }
                }
            return results;
        }

        private static bool AabbOverlaps(Structs.AABB a, Vector2 min, Vector2 max)
        {
            return !(a.Max.X < min.X || a.Min.X > max.X || a.Max.Y < min.Y || a.Min.Y > max.Y);
        }

        private static bool AabbIntersectsCircle(Structs.AABB aabb, Vector2 c, float r)
        {
            float cx = MathF.Max(aabb.Min.X, MathF.Min(c.X, aabb.Max.X));
            float cy = MathF.Max(aabb.Min.Y, MathF.Min(c.Y, aabb.Max.Y));
            float dx = c.X - cx;
            float dy = c.Y - cy;
            return (dx * dx + dy * dy) <= r * r;
        }

        private static bool ShapeIntersectsCircle(PhysicsObject obj, Vector2 c, float r)
        {
            switch (obj.Shape.ShapeType)
            {
                case ShapeTypeEnum.Circle:
                    var circle = (Shapes.CirclePhysShape)obj.Shape;
                    float dist2 = Vector2.DistanceSquared(obj.Center, c);
                    float rr = circle.Radius + r;
                    return dist2 <= rr * rr;
                case ShapeTypeEnum.Box:
                case ShapeTypeEnum.Polygon:
                    var verts = obj.Shape.GetTransformedVertices(obj.Center, obj.Angle);
                    // Test against edges; early out if circle center inside polygon
                    if (PointInPolygon(c, verts)) return true;
                    for (int i = 0; i < verts.Length; i++)
                    {
                        Vector2 a = verts[i];
                        Vector2 b = verts[(i + 1) % verts.Length];
                        float d = DistancePointToSegment(c, a, b);
                        if (d <= r) return true;
                    }
                    return false;
                default:
                    return false;
            }
        }

        private static bool PointInPolygon(Vector2 p, Vector2[] verts)
        {
            bool inside = false;
            for (int i = 0, j = verts.Length - 1; i < verts.Length; j = i++)
            {
                var pi = verts[i];
                var pj = verts[j];
                bool intersect = ((pi.Y > p.Y) != (pj.Y > p.Y)) &&
                                 (p.X < (pj.X - pi.X) * (p.Y - pi.Y) / (pj.Y - pi.Y + 1e-6f) + pi.X);
                if (intersect) inside = !inside;
            }
            return inside;
        }

        private static float DistancePointToSegment(Vector2 p, Vector2 a, Vector2 b)
        {
            Vector2 ab = b - a;
            float t = Vector2.Dot(p - a, ab) / MathF.Max(1e-6f, Vector2.Dot(ab, ab));
            t = MathF.Max(0f, MathF.Min(1f, t));
            Vector2 proj = a + ab * t;
            return (p - proj).Length();
        }
        private void AddGravity(PhysicsObject obj, float dt)
        {
            if (!EnableGlobalGravity && !EnablePointGravity)

            {

                return; // No gravity applied if both are disabled

            }
            obj.Velocity += GetGravityVector(obj) * dt;
        }
        private void ApplyAerodynamicForce(PhysicsObject obj, float dt)
        {
            if (!EnableAerodynamics || obj.Locked || obj.Sleeping)
            {
                return;
            }

            Vector2 relativeVelocity = obj.Velocity - Wind;
            float speedSquared = relativeVelocity.LengthSquared();

            if (speedSquared > 0)

            {

                float speed = (float)Math.Sqrt(speedSquared);

                Vector2 dragDirection = relativeVelocity / speed;

                // Quadratic drag magnitude: 0.5 * density * Cd * area * v^2 (assuming area = 1 for simplicity)

                float dragMagnitude = 0.5f * AirDensity * DragCoefficient * speedSquared;

                Vector2 dragForce = -dragDirection * dragMagnitude;



                // Apply acceleration: force / mass * dt

                if (obj.Mass > 0 && obj.Mass < float.MaxValue)

                {

                    obj.Velocity += (dragForce / obj.Mass) * dt;

                }

            }

        }

        private void ApplyConstants(PhysicsObject obj, float dt)
        {
            if (obj.Locked || obj.Sleeping)
            {
                return;
            }

            AddGravity(obj, dt);

            var friction = Friction * dt;

            // Store velocity in a temporary variable.
            var velocity = obj.Velocity;
            velocity.X += velocity.X == 0 ? 0 : velocity.X > 0 ? -friction : friction;
            velocity.Y += velocity.Y == 0 ? 0 : velocity.Y > 0 ? -friction : friction;
            // Assign the modified velocity back.
            obj.Velocity = velocity;
            // Added: Apply aerodynamic drag

            ApplyAerodynamicForce(obj, dt);

            if (obj.Center.Y > 2000 || obj.Center.Y < -2000 || obj.Center.X > 2000 || obj.Center.X < -2000)
            {
                RemovalQueue.Enqueue(obj);
            }
        }


        private Vector2 CalculatePointGravity(PhysicsObject obj)
        {
            var forces = new Vector2(0, 0);

            if (obj.Locked || !EnablePointGravity)

            {

                return forces; // Return zero if point gravity is disabled

            }

            foreach (var gpt in ListGravityObjects)
            {
                var diff = gpt.Center - obj.Center;
                PhysMath.RoundToZero(ref diff, 5F);

                // Apply inverse square law
                var falloffMultiplier = gpt.Mass / diff.LengthSquared();

                diff.X = (int)diff.X == 0 ? 0 : diff.X * falloffMultiplier;
                diff.Y = (int)diff.Y == 0 ? 0 : diff.Y * falloffMultiplier;

                if (diff.Length() > .005F)
                {
                    forces += diff;
                }
            }

            return forces;
        }

        private PhysicsObject CheckObjectAtPoint(Vector2 p)
        {
            foreach (var physicsObject in ListStaticObjects)
            {
                if (physicsObject.Contains(p))
                {
                    return physicsObject;
                }
            }

            return null;
        }

        private Vector2 GetGravityVector(PhysicsObject obj)
        {
            var pointGravity = EnablePointGravity ? CalculatePointGravity(obj) : Vector2.Zero;

            var globalGravity = EnableGlobalGravity ? Gravity : Vector2.Zero;

            return pointGravity + globalGravity;
        }

        private void ProcessRemovalQueue()
        {
            while (RemovalQueue.Count > 0)
            {
                var obj = RemovalQueue.Dequeue();
                ListStaticObjects.Remove(obj);
                ListGravityObjects.Remove(obj);
            }
        }

        public void HandleConstraints(float dt)
        {
            foreach (var constraint in Constraints)
            {
                constraint.ApplyConstraint(dt);
            }
        }

        private void UpdatePhysics(float dt)
        {
            // Loop over physics iterations.
            for (int iter = 0; iter < PHYSICS_ITERATIONS; iter++)
            {
                //TODO: Constraints
                //HandleConstraints(dt);
                
                // Use a for-loop to iterate over collision pairs.
                for (int i = 0; i < ListCollisionPairs.Count; i++)
                {
                    var pair = ListCollisionPairs[i];
                    var objA = pair.A;
                    var objB = pair.B;

                    // Skip narrow phase if both objects are sleeping.
                    if (objA.Sleeping && objB.Sleeping)
                        continue;

                    // Cache shape references.
                    var shapeA = objA.Shape;
                    var shapeB = objB.Shape;

                    // Retrieve a manifold from the pool.
                    Manifold m = _manifoldPool.Get();
                    bool collision = false;

                    // Set ordering: if objA is a circle and objB is a box, swap them.
                    if (shapeA.ShapeType == ShapeTypeEnum.Circle && (shapeB.ShapeType == ShapeTypeEnum.Box || shapeB.ShapeType == ShapeTypeEnum.Polygon))
                    {
                        m.A = objB;
                        m.B = objA;
                    }
                    else
                    {
                        m.A = objA;
                        m.B = objB;
                    }

                    // Cache again for m.A and m.B.
                    var shapeA2 = m.A.Shape;
                    var shapeB2 = m.B.Shape;

                    // Determine collision detection method based on shape types.
                    if (shapeA2.ShapeType == ShapeTypeEnum.Box || shapeA2.ShapeType == ShapeTypeEnum.Polygon)
                    {
                        if (shapeB2.ShapeType == ShapeTypeEnum.Box || shapeB2.ShapeType == ShapeTypeEnum.Polygon)
                        {
                            collision = Collision.PolygonVsPolygon(ref m);
                        }
                        else if (shapeB2.ShapeType == ShapeTypeEnum.Circle)
                        {
                            collision = Collision.PolygonVsCircle(ref m);
                        }
                    }
                    else if (shapeA2.ShapeType == ShapeTypeEnum.Circle && shapeB2.ShapeType == ShapeTypeEnum.Circle)
                    {
                        collision = Collision.CirclevsCircle(ref m);
                    }

                    // Resolve collision if detected.
                    if (collision)
                    {

                        // Here, instead of immediately waking sleeping objects, we compute a rough impulse magnitude.
                        // (For example, you might approximate impulse as the penetration depth times relative velocity along the normal.)
                        float relativeVel = Math.Abs(Vector2.Dot(m.B.Velocity - m.A.Velocity, m.Normal));
                        float impulseApprox = m.Penetration * relativeVel;

                        // Only wake if a significant impulse is delivered.
                        if (impulseApprox > WakeImpulseThreshold)
                        {
                            if (objA.Sleeping && !objA.Locked)
                                objA.Wake();
                            if (objB.Sleeping && !objB.Locked)
                                objB.Wake();
                        }

                        // Add to object contact points once per physics tick
                        if (iter == PHYSICS_ITERATIONS - 1)
                        {
                            m.A.AddContact(m.B, m.ContactPoint, m.Normal);
                            m.B.AddContact(m.A, m.ContactPoint, -m.Normal);
                        }

                        // Resolve Collision
                        Collision.ResolveCollisionRotational(ref m);
                        Collision.PositionalCorrection(ref m);
                        Collision.AngularPositionalCorrection(ref m);
                    }
                    else
                    {
                        // Return manifold to pool if no collision.
                        _manifoldPool.Return(m);
                    }
                }
            }

            // Process static objects.
            for (int i = 0; i < ListStaticObjects.Count; i++)
            {
                var staticObj = ListStaticObjects[i];
                ApplyConstants(staticObj, dt);
                staticObj.Update(dt);
            }
            HandleBoundaries(dt);
        }
        private void HandleBoundaries(float dt)

        {

            float rightWall = 2000f; // ADDED: Assumed right wall position based on removal threshold; adjust as needed

            foreach (var obj in ListStaticObjects)

            {

                if (obj.Center.X >= rightWall && !obj.Locked)

                {

                    //obj.Center = new Vector2(rightWall, obj.Center.Y); // ADDED: Clamp position to wall

                    if (obj.Velocity.X > 0)

                    {

                        obj.Velocity = new Vector2(0f, obj.Velocity.Y); // ADDED: Stop horizontal velocity if moving right

                    }

                }

            }
        }


            #endregion

            #region Broad Phase Collision Detection

            private void BroadPhase_GeneratePairs()
        {
            // Reuse the ListCollisionPairs (clear it first)
            ListCollisionPairs.Clear();

            // Clear reusable structures to avoid allocations
            _spatialHash.Clear();
            _pairSet.Clear();

            float cellSize = SpatialHashCellSize;

            // Populate the spatial hash.
            foreach (var obj in ListStaticObjects)
            {
                // Get min / max extents, divide by cellSize for grid coordinates.
                int minX = (int)Math.Floor(obj.Aabb.Min.X / cellSize);
                int minY = (int)Math.Floor(obj.Aabb.Min.Y / cellSize);
                int maxX = (int)Math.Floor(obj.Aabb.Max.X / cellSize);
                int maxY = (int)Math.Floor(obj.Aabb.Max.Y / cellSize);


                for (int x = minX; x <= maxX; x++)
                {
                    for (int y = minY; y <= maxY; y++)
                    {
                        var key = (x, y);
                        if (!_spatialHash.TryGetValue(key, out List<PhysicsObject> cellList))
                        {
                            cellList = new List<PhysicsObject>();
                            _spatialHash[key] = cellList;
                        }
                        cellList.Add(obj);
                    }
                }
            }

            // Use the reusable hash set to avoid duplicate pairs.
            foreach (var cell in _spatialHash.Values)
            {
                int count = cell.Count;
                if (count > 1)
                {
                    for (int i = 0; i < count - 1; i++)
                    {
                        for (int j = i + 1; j < count; j++)
                        {
                            PhysicsObject objA = cell[i];
                            PhysicsObject objB = cell[j];

                            // Skip pairs where both objects are sleeping.
                            if (objA.Sleeping && objB.Sleeping)
                            continue;

                            // Add the pair if it has not already been processed.
                            if (_pairSet.Add((objA, objB)))
                            {
                                ListCollisionPairs.Add(new CollisionPair(objA, objB));
                            }
                        }
                    }
                }
            }
        }

        #endregion

        #region Private Helper Classes

        /// <summary>
        /// Custom comparer for collision pair tuples so that the order of objects does not matter.
        /// </summary>
        private class PhysicsObjectPairComparer : IEqualityComparer<(PhysicsObject, PhysicsObject)>
        {
            public bool Equals((PhysicsObject, PhysicsObject) x, (PhysicsObject, PhysicsObject) y)
            {
                return (ReferenceEquals(x.Item1, y.Item1) && ReferenceEquals(x.Item2, y.Item2)) ||
                       (ReferenceEquals(x.Item1, y.Item2) && ReferenceEquals(x.Item2, y.Item1));
            }

            public int GetHashCode((PhysicsObject, PhysicsObject) pair)
            {
                // XOR is order-independent.
                return pair.Item1.GetHashCode() ^ pair.Item2.GetHashCode();
            }
        }

        #endregion
    }
}
