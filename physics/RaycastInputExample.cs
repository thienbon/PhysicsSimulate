using System.Numerics;
using physics.Engine;
using physics.Engine.Objects;
using physics.Engine.Input;
using System;


namespace physics
{
    /// <summary>
    /// Example of how to add raycast functionality to your InputManager
    /// </summary>
    public class RaycastInputExample
    {
        private PhysicsSystem physicsSystem;
        private InputManager inputManager;

        public RaycastInputExample(PhysicsSystem physicsSystem, InputManager inputManager)
        {
            this.physicsSystem = physicsSystem;
            this.inputManager = inputManager;
        }

        /// <summary>
        /// Add this to your InputManager's OnKeyPressed method
        /// Example: Press 'R' to cast a ray from mouse position
        /// </summary>
        public void OnKeyR_Press(Vector2 mouseWorldPosition)
        {
            Console.WriteLine("=== RAYCAST ON KEY R ===");
            
            // Cast a ray to the right from mouse position
            Vector2 direction = Vector2.Normalize(new Vector2(1, 0));
            float maxDistance = 500f;

            if (physicsSystem.Raycast(mouseWorldPosition, direction, maxDistance, out var hit))
            {
                Console.WriteLine($"Ray from mouse hit: {hit.Object.Shape.ShapeType}");
                Console.WriteLine($"Hit point: {hit.Point}");
                Console.WriteLine($"Distance: {hit.Distance:F2}");
                
                // Apply force to hit object
                hit.Object.Velocity += hit.Normal * 100f;
                Console.WriteLine("Applied force to hit object!");
            }
            else
            {
                Console.WriteLine("Ray from mouse didn't hit anything");
            }
        }

        /// <summary>
        /// Add this to your InputManager's OnKeyPressed method
        /// Example: Press 'C' to find objects near mouse
        /// </summary>
        public void OnKeyC_Press(Vector2 mouseWorldPosition)
        {
            Console.WriteLine("=== CIRCLE QUERY ON KEY C ===");
            
            float radius = 100f;
            var objects = physicsSystem.QueryCircle(mouseWorldPosition, radius, narrowPhase: true);
            
            Console.WriteLine($"Found {objects.Count} objects within {radius} units of mouse");
            
            foreach (var obj in objects)
            {
                float distance = Vector2.Distance(mouseWorldPosition, obj.Center);
                Console.WriteLine($"  - {obj.Shape.ShapeType} at distance {distance:F2}");
            }
        }

        /// <summary>
        /// Add this to your InputManager's OnKeyPressed method
        /// Example: Press 'B' to find objects in a box around mouse
        /// </summary>
        public void OnKeyB_Press(Vector2 mouseWorldPosition)
        {
            Console.WriteLine("=== BOX QUERY ON KEY B ===");
            
            Vector2 boxSize = new Vector2(200, 150);
            Vector2 min = mouseWorldPosition - boxSize / 2;
            Vector2 max = mouseWorldPosition + boxSize / 2;
            
            var objects = physicsSystem.QueryAabb(min, max);
            
            Console.WriteLine($"Found {objects.Count} objects in box from {min} to {max}");
            
            foreach (var obj in objects)
            {
                Console.WriteLine($"  - {obj.Shape.ShapeType} at {obj.Center}");
            }
        }

        /// <summary>
        /// Add this to your InputManager's OnKeyPressed method
        /// Example: Press 'L' to check line of sight from mouse to center of screen
        /// </summary>
        public void OnKeyL_Press(Vector2 mouseWorldPosition)
        {
            Console.WriteLine("=== LINE OF SIGHT ON KEY L ===");
            
            Vector2 target = new Vector2(400, 300); // Center of screen
            Vector2 direction = target - mouseWorldPosition;
            float distance = direction.Length();
            direction = Vector2.Normalize(direction);

            if (physicsSystem.Raycast(mouseWorldPosition, direction, distance, out var hit))
            {
                Console.WriteLine($"Line of sight BLOCKED by {hit.Object.Shape.ShapeType}");
                Console.WriteLine($"Blocked at distance {hit.Distance:F2}");
            }
            else
            {
                Console.WriteLine("Line of sight CLEAR to target");
            }
        }

        /// <summary>
        /// Add this to your InputManager's OnMouseButtonPressed method
        /// Example: Right-click to cast a ray in random direction
        /// </summary>
        public void OnRightClick_RandomRaycast(Vector2 mouseWorldPosition)
        {
            Console.WriteLine("=== RANDOM RAYCAST ON RIGHT CLICK ===");
            
            // Random direction
            float angle = (float)(System.Random.Shared.NextDouble() * 2 * Math.PI);
            Vector2 direction = new Vector2((float)Math.Cos(angle), (float)Math.Sin(angle));
            float maxDistance = 300f;

            if (physicsSystem.Raycast(mouseWorldPosition, direction, maxDistance, out var hit))
            {
                Console.WriteLine($"Random ray hit: {hit.Object.Shape.ShapeType}");
                Console.WriteLine($"Hit point: {hit.Point}");
                
                // Push the hit object
                hit.Object.Velocity += hit.Normal * 150f;
            }
            else
            {
                Console.WriteLine("Random ray missed");
            }
        }

        /// <summary>
        /// Add this to your game loop for continuous mouse hover detection
        /// </summary>
        public void UpdateMouseHover(Vector2 mouseWorldPosition)
        {
            // Only check every few frames to avoid spam
            if (System.Environment.TickCount % 100 < 16) // Roughly every 100ms
            {
                var nearbyObjects = physicsSystem.QueryCircle(mouseWorldPosition, 80f, narrowPhase: true);
                
                if (nearbyObjects.Count > 0)
                {
                    // Find closest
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

                    if (closest != null)
                    {
                        // You could highlight the object here
                        Console.WriteLine($"Mouse hovering over {closest.Shape.ShapeType} (distance: {closestDistance:F1})");
                    }
                }
            }
        }

        /// <summary>
        /// Example: Add this to your InputManager's OnKeyPressed method
        /// Press 'D' to debug raycast in multiple directions
        /// </summary>
        public void OnKeyD_Press(Vector2 mouseWorldPosition)
        {
            Console.WriteLine("=== DEBUG MULTIPLE RAYCASTS ON KEY D ===");
            
            Vector2[] directions = {
                new Vector2(1, 0),   // Right
                new Vector2(0, 1),   // Down
                new Vector2(-1, 0),  // Left
                new Vector2(0, -1),  // Up
                Vector2.Normalize(new Vector2(1, 1)),   // Diagonal
                Vector2.Normalize(new Vector2(-1, 1))   // Other diagonal
            };

            float maxDistance = 200f;

            for (int i = 0; i < directions.Length; i++)
            {
                Vector2 dir = directions[i];
                if (physicsSystem.Raycast(mouseWorldPosition, dir, maxDistance, out var hit))
                {
                    Console.WriteLine($"Ray {i + 1} ({dir}): HIT {hit.Object.Shape.ShapeType} at distance {hit.Distance:F1}");
                }
                else
                {
                    Console.WriteLine($"Ray {i + 1} ({dir}): MISS");
                }
            }
        }
    }
}
