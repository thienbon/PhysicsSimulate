using System.Numerics;
using physics.Engine;
using physics.Engine.Shaders;
using physics.Engine.Objects;
using System;


namespace physics
{
    /// <summary>
    /// Simple demo showing how to use the raycast functions and display their data
    /// </summary>
    public class RaycastDemo
    {
        private PhysicsSystem physicsSystem;

        public RaycastDemo(PhysicsSystem physicsSystem)
        {
            this.physicsSystem = physicsSystem;
        }

        /// <summary>
        /// Example 1: Basic raycast from a point in a direction
        /// </summary>
        public void BasicRaycastExample()
        {
            // Cast a ray from position (100, 100) pointing to the right
            Vector2 startPoint = new Vector2(100, 100);
            Vector2 direction = Vector2.Normalize(new Vector2(1, 0)); // Normalized direction pointing right
            float maxDistance = 500f; // Maximum distance to check

            if (physicsSystem.Raycast(startPoint, direction, maxDistance, out var hit))
            {
                // Ray hit something!
                Console.WriteLine("=== RAYCAST HIT ===");
                Console.WriteLine($"Start Point: {startPoint}");
                Console.WriteLine($"Direction: {direction}");
                Console.WriteLine($"Hit Point: {hit.Point}");
                Console.WriteLine($"Hit Normal: {hit.Normal}");
                Console.WriteLine($"Distance: {hit.Distance:F2}");
                Console.WriteLine($"Object Type: {hit.Object.Shape.ShapeType}");
                Console.WriteLine($"Object Center: {hit.Object.Center}");
                Console.WriteLine($"Object Velocity: {hit.Object.Velocity}");
            }
            else
            {
                Console.WriteLine("=== RAYCAST MISS ===");
                Console.WriteLine($"Ray from {startPoint} in direction {direction} didn't hit anything within {maxDistance} units");
            }
        }

        /// <summary>
        /// Example 2: Circle query - find all objects in a circular area
        /// </summary>
        public void CircleQueryExample()
        {
            Vector2 center = new Vector2(300, 300);
            float radius = 100f;

            // Fast broad-phase only (less accurate but faster)
            var objectsInRange = physicsSystem.QueryCircle(center, radius, narrowPhase: false);
            Console.WriteLine($"=== CIRCLE QUERY (Broad-phase) ===");
            Console.WriteLine($"Center: {center}, Radius: {radius}");
            Console.WriteLine($"Found {objectsInRange.Count} objects in range");

            // Accurate with narrow-phase (slower but more accurate)
            var accurateObjects = physicsSystem.QueryCircle(center, radius, narrowPhase: true);
            Console.WriteLine($"=== CIRCLE QUERY (Narrow-phase) ===");
            Console.WriteLine($"Found {accurateObjects.Count} objects in range (accurate)");

            foreach (var obj in accurateObjects)
            {
                float distance = Vector2.Distance(center, obj.Center);
                Console.WriteLine($"  - Object at {obj.Center}, distance: {distance:F2}, type: {obj.Shape.ShapeType}");
            }
        }

        /// <summary>
        /// Example 3: Box query - find all objects in a rectangular area
        /// </summary>
        public void BoxQueryExample()
        {
            Vector2 min = new Vector2(100, 100);
            Vector2 max = new Vector2(400, 300);

            var objectsInBox = physicsSystem.QueryAabb(min, max);
            Console.WriteLine($"=== BOX QUERY ===");
            Console.WriteLine($"Box from {min} to {max}");
            Console.WriteLine($"Found {objectsInBox.Count} objects in box");

            foreach (var obj in objectsInBox)
            {
                Console.WriteLine($"  - Object at {obj.Center}, type: {obj.Shape.ShapeType}");
            }
        }

        /// <summary>
        /// Example 4: Mouse picking - find object under mouse cursor
        /// </summary>
        public PhysicsObject GetObjectUnderMouse(Vector2 mouseWorldPosition)
        {
            // Find objects near the mouse cursor
            var nearbyObjects = physicsSystem.QueryCircle(mouseWorldPosition, 50f, narrowPhase: true);
            
            if (nearbyObjects.Count == 0)
            {
                Console.WriteLine($"No objects near mouse at {mouseWorldPosition}");
                return null;
            }

            // Find the closest one
            PhysicsObject closest = null;
            float closestDistance = float.MaxValue;
            
            foreach (var obj in nearbyObjects)
            {
                float distance = Vector2.Distance(mouseWorldPosition, obj.Center);
                if (distance < closestDistance)
                {
                    closestDistance = distance;
                    closest = obj;
                }
            }

            Console.WriteLine($"=== MOUSE PICKING ===");
            Console.WriteLine($"Mouse at: {mouseWorldPosition}");
            Console.WriteLine($"Closest object: {closest?.Shape.ShapeType} at {closest?.Center}");
            Console.WriteLine($"Distance: {closestDistance:F2}");

            return closest;
        }

        /// <summary>
        /// Example 5: Line of sight check
        /// </summary>
        public bool CheckLineOfSight(Vector2 from, Vector2 to)
        {
            Vector2 direction = to - from;
            float distance = direction.Length();
            direction = Vector2.Normalize(direction);

            Console.WriteLine($"=== LINE OF SIGHT CHECK ===");
            Console.WriteLine($"From: {from} to: {to}");
            Console.WriteLine($"Distance: {distance:F2}");

            if (physicsSystem.Raycast(from, direction, distance, out var hit))
            {
                Console.WriteLine($"BLOCKED! Hit {hit.Object.Shape.ShapeType} at {hit.Point}");
                Console.WriteLine($"Hit distance: {hit.Distance:F2}");
                return false; // Line of sight blocked
            }
            else
            {
                Console.WriteLine("CLEAR! No obstacles in the way");
                return true; // Line of sight clear
            }
        }

        /// <summary>
        /// Example 6: Weapon targeting
        /// </summary>
        public void FireWeapon(Vector2 weaponPosition, Vector2 targetDirection, float weaponRange = 300f)
        {
            Vector2 normalizedDir = Vector2.Normalize(targetDirection);
            
            Console.WriteLine($"=== WEAPON FIRE ===");
            Console.WriteLine($"Weapon at: {weaponPosition}");
            Console.WriteLine($"Target direction: {normalizedDir}");
            Console.WriteLine($"Weapon range: {weaponRange}");

            if (physicsSystem.Raycast(weaponPosition, normalizedDir, weaponRange, out var hit))
            {
                Console.WriteLine($"HIT! Target: {hit.Object.Shape.ShapeType}");
                Console.WriteLine($"Hit point: {hit.Point}");
                Console.WriteLine($"Hit normal: {hit.Normal}");
                Console.WriteLine($"Distance: {hit.Distance:F2}");
                
                // Apply weapon effects (example)
                hit.Object.Velocity += hit.Normal * 100f; // Knockback
                Console.WriteLine($"Applied knockback force to target");
            }
            else
            {
                Console.WriteLine("MISS! No target in range");
            }
        }

        /// <summary>
        /// Example 7: Area damage
        /// </summary>
        public void ApplyAreaDamage(Vector2 explosionCenter, float explosionRadius, float damage)
        {
            Console.WriteLine($"=== AREA DAMAGE ===");
            Console.WriteLine($"Explosion at: {explosionCenter}");
            Console.WriteLine($"Radius: {explosionRadius}");
            Console.WriteLine($"Damage: {damage}");

            var affectedObjects = physicsSystem.QueryCircle(explosionCenter, explosionRadius, narrowPhase: true);
            
            Console.WriteLine($"Affected {affectedObjects.Count} objects:");
            
            foreach (var obj in affectedObjects)
            {
                float distance = Vector2.Distance(explosionCenter, obj.Center);
                float damageMultiplier = 1f - (distance / explosionRadius); // Damage falls off with distance
                float actualDamage = damage * damageMultiplier;
                
                Console.WriteLine($"  - {obj.Shape.ShapeType} at {obj.Center}");
                Console.WriteLine($"    Distance: {distance:F2}, Damage: {actualDamage:F1}");
                
                // Apply damage (example - you'd need to add health properties to PhysicsObject)
                Vector2 awayFromCenter = Vector2.Normalize(obj.Center - explosionCenter);
                obj.Velocity += awayFromCenter * 50f; // Push objects away from explosion
            }
        }

        /// <summary>
        /// Example 8: Debug visualization - show raycast results
        /// </summary>
        public void DebugRaycast(Vector2 start, Vector2 direction, float maxDistance, string label = "")
        {
            Console.WriteLine($"=== DEBUG RAYCAST {label} ===");
            Console.WriteLine($"Start: {start}");
            Console.WriteLine($"Direction: {direction}");
            Console.WriteLine($"Max Distance: {maxDistance}");

            if (physicsSystem.Raycast(start, direction, maxDistance, out var hit))
            {
                Console.WriteLine($"HIT: {hit.Object.Shape.ShapeType} at {hit.Point}");
                Console.WriteLine($"Normal: {hit.Normal}, Distance: {hit.Distance:F2}");
                
                // You could draw a line from start to hit.Point here
                Console.WriteLine($"Visual: Line from {start} to {hit.Point}");
            }
            else
            {
                Vector2 endPoint = start + direction * maxDistance;
                Console.WriteLine($"MISS: Ray goes to {endPoint}");
                Console.WriteLine($"Visual: Line from {start} to {endPoint}");
            }
        }

        /// <summary>
        /// Run all examples
        /// </summary>
        public void RunAllExamples()
        {
            Console.WriteLine("=== RAYCAST DEMO START ===");
            
            BasicRaycastExample();
            Console.WriteLine();
            
            CircleQueryExample();
            Console.WriteLine();
            
            BoxQueryExample();
            Console.WriteLine();
            
            // Example with mouse position
            GetObjectUnderMouse(new Vector2(200, 200));
            Console.WriteLine();
            
            // Line of sight example
            CheckLineOfSight(new Vector2(100, 100), new Vector2(500, 300));
            Console.WriteLine();
            
            // Weapon example
            FireWeapon(new Vector2(150, 150), new Vector2(1, 0), 200f);
            Console.WriteLine();
            
            // Area damage example
            ApplyAreaDamage(new Vector2(300, 200), 150f, 100f);
            Console.WriteLine();
            
            // Debug visualization
            DebugRaycast(new Vector2(50, 50), Vector2.Normalize(new Vector2(1, 1)), 300f, "Diagonal");
            
            Console.WriteLine("=== RAYCAST DEMO END ===");
        }
    }
}
