using SFML.Graphics;
using SFML.System;
using SFML.Window;
using System;
using System.Numerics;
using physics.Engine.Classes.ObjectTemplates;
using physics.Engine.Shaders;
using physics.Engine.Helpers;

namespace physics.Engine.Input
{
    public class InputManager
    {
        private RenderWindow window;
        private PhysicsSystem physicsSystem;
        private View view;

        // Input state properties.
        public bool IsGrabbing { get; private set; } = false;
        public bool IsMousePressedLeft { get; private set; } = false;
        public bool IsMousePressedRight { get; private set; } = false;
        public bool IsCreatingBox { get; private set; } = false;
        public bool IsPanning { get; private set; } = false;

        public Vector2 StartPoint { get; private set; }
        public Vector2 MousePosition { get; private set; }
        public Vector2 BoxStartPoint { get; private set; }
        public Vector2 BoxEndPoint { get; private set; }
        public Vector2 PanStartPos { get; private set; }

        private float launchTimer = 0f;
        private const float LaunchInterval = 0.035f;
        private const float playerMoveSpeed = 100f; // adjust speed as needed

        // Key state for polling important keys.
        private KeyState keyState = new KeyState();

        public InputManager(RenderWindow window, PhysicsSystem physicsSystem, View view)
        {
            this.window = window;
            this.physicsSystem = physicsSystem;
            this.view = view;

            // Subscribe to window events.
            window.MouseButtonPressed += OnMouseButtonPressed;
            window.MouseButtonReleased += OnMouseButtonReleased;
            window.MouseMoved += OnMouseMoved;
            //window.MouseWheelScrolled += OnMouseWheelScrolled;
            window.KeyPressed += OnKeyPressed;
            window.KeyReleased += OnKeyReleased;
        }

        // Called once per frame to handle continuous actions.
        public void Update(float deltaTime)
        {
            if (IsGrabbing)
            {
                physicsSystem.HoldActiveAtPoint(MousePosition);
            }
            else if (IsMousePressedLeft)
            {
                launchTimer += deltaTime;
                if (launchTimer >= LaunchInterval)
                {
                    ActionTemplates.launch(
                        physicsSystem,
                        ObjectTemplates.CreateMedBall(StartPoint.X, StartPoint.Y),
                        StartPoint,
                        MousePosition);
                    launchTimer = 0f;
                }
            }
        }

        private void OnMouseButtonPressed(object sender, MouseButtonEventArgs e)
        {
            Vector2 worldPos = window.MapPixelToCoords(new Vector2i(e.X, e.Y), view).ToSystemNumerics();

            if (e.Button == Mouse.Button.Left)
            {
                if (physicsSystem.ActivateAtPoint(worldPos))
                {
                    IsGrabbing = true;
                    return;
                }
                StartPoint = worldPos;
                IsMousePressedLeft = true;
                launchTimer = 0f;
            }
            else if (e.Button == Mouse.Button.Right)
            {
                bool objectFound = physicsSystem.ActivateAtPoint(worldPos);
                if (objectFound)
                {
                    if (IsGrabbing)
                    {
                        PhysicsSystem.ActiveObject.CanRotate = false;
                        PhysicsSystem.ActiveObject.Locked = true;
                    }
                    else
                    {
                        physicsSystem.RemoveActiveObject();
                    }
                }
                else
                {
                    // Right-click raycast test - cast a ray in random direction
                    Console.WriteLine($"=== RIGHT-CLICK RAYCAST TEST ===");
                    Console.WriteLine($"Mouse position: {worldPos}");
                    
                    // Random direction
                    float angle = (float)(System.Random.Shared.NextDouble() * 2 * Math.PI);
                    Vector2 direction = new Vector2((float)Math.Cos(angle), (float)Math.Sin(angle));
                    float maxDistance = 300f;
                    
                    Console.WriteLine($"Random direction: {direction}");
                    Console.WriteLine($"Max distance: {maxDistance}");
                    
                    if (physicsSystem.Raycast(worldPos, direction, maxDistance, out var hit))
                    {
                        Console.WriteLine($"HIT! Object: {hit.Object.Shape.ShapeType}");
                        Console.WriteLine($"Hit point: {hit.Point}");
                        Console.WriteLine($"Distance: {hit.Distance:F2}");
                        
                        // Push the hit object
                        hit.Object.Velocity += hit.Normal * 150f;
                        Console.WriteLine("Applied push force!");
                    }
                    else
                    {
                        Console.WriteLine("MISS! Random ray didn't hit anything");
                    }
                    
                    IsCreatingBox = true;
                    BoxStartPoint = worldPos;
                    BoxEndPoint = worldPos;
                }
                IsMousePressedRight = true;
            }
            else if (e.Button == Mouse.Button.Middle)
            {
                IsPanning = true;
                PanStartPos = new Vector2(e.X, e.Y);
            }
        }

        private void OnMouseButtonReleased(object sender, MouseButtonEventArgs e)
        {
            if (e.Button == Mouse.Button.Left)
            {
                if (IsGrabbing)
                {
                    physicsSystem.ReleaseActiveObject();
                    IsGrabbing = false;
                    return;
                }
                if (IsMousePressedLeft)
                {
                    IsMousePressedLeft = false;
                    launchTimer = 0f;
                }
            }
            else if (e.Button == Mouse.Button.Right)
            {
                if (IsCreatingBox)
                {
                    float minX = Math.Min(BoxStartPoint.X, BoxEndPoint.X);
                    float minY = Math.Min(BoxStartPoint.Y, BoxEndPoint.Y);
                    float maxX = Math.Max(BoxStartPoint.X, BoxEndPoint.X);
                    float maxY = Math.Max(BoxStartPoint.Y, BoxEndPoint.Y);
                    ObjectTemplates.CreateBox(new Vector2(minX, minY), (int)maxX - (int)minX, (int)maxY - (int)minY);
                    IsCreatingBox = false;
                }
                IsMousePressedRight = false;
            }
            else if (e.Button == Mouse.Button.Middle)
            {
                IsPanning = false;
            }
        }

        private void OnMouseMoved(object sender, MouseMoveEventArgs e)
        {
            MousePosition = window.MapPixelToCoords(new Vector2i(e.X, e.Y), view).ToSystemNumerics();

            if (IsPanning)
            {
                Vector2i prevPixelPos = new Vector2i((int)PanStartPos.X, (int)PanStartPos.Y);
                Vector2i currentPixelPos = new Vector2i(e.X, e.Y);
                Vector2 worldPrev = window.MapPixelToCoords(prevPixelPos, view).ToSystemNumerics();
                Vector2 worldCurrent = window.MapPixelToCoords(currentPixelPos, view).ToSystemNumerics();
                Vector2 delta = worldPrev - worldCurrent;
                view.Center += delta.ToSfml();
                PanStartPos = new Vector2(e.X, e.Y);
            }

            if (IsCreatingBox)
            {
                BoxEndPoint = MousePosition;
            }
            else if (IsMousePressedRight)
            {
                Vector2 worldPos = window.MapPixelToCoords(new Vector2i(e.X, e.Y), view).ToSystemNumerics();
                if (physicsSystem.ActivateAtPoint(worldPos))
                {
                    physicsSystem.RemoveActiveObject();
                }
            }
        }

        private void OnMouseWheelScrolled(object sender, MouseWheelScrollEventArgs e)
        {
            Console.WriteLine("Scroll delta: " + e.Delta);
            //Uncomment to enable zooming:
             if (e.Delta > 0)
            {
                view.Zoom(0.9f);
            }
            else
            {
                view.Zoom(1.1f);
            }
        }

        private void OnKeyPressed(object sender, KeyEventArgs e)
        {
            switch (e.Code)
            {
                case Keyboard.Key.Space:
                    keyState.Space = true;
                    physicsSystem.FreezeStaticObjects();
                    break;
                case Keyboard.Key.P:
                    ActionTemplates.changeShader(physicsSystem, new SFMLPolyShader());
                    break;
                case Keyboard.Key.V:
                    // Optionally switch shaders.
                    break;
                case Keyboard.Key.G:
                    ObjectTemplates.CreateAttractor(MousePosition.X, MousePosition.Y);
                    break;
                case Keyboard.Key.F1:
                    physicsSystem.ToggleGlobalGravity();
                    Console.WriteLine($"Global gravity: {(physicsSystem.EnableGlobalGravity ? "ON" : "OFF")}");
                    break;
                case Keyboard.Key.F2:
                    physicsSystem.ToggleAerodynamics();
                    Console.WriteLine($"Aero Dynamics: {(physicsSystem.EnableAerodynamics ? "ON" : "OFF")}");
                    break;
                case Keyboard.Key.R:
                    // Raycast test - cast a ray from mouse position to the right
                    Vector2 direction = Vector2.Normalize(new Vector2(1, 0));
                    float maxDistance = 500f;
                    Console.WriteLine($"=== RAYCAST TEST (Key R) ===");
                    Console.WriteLine($"Mouse position: {MousePosition}");
                    Console.WriteLine($"Direction: {direction}");
                    
                    if (physicsSystem.Raycast(MousePosition, direction, maxDistance, out var hit))
                    {
                        Console.WriteLine($"HIT! Object: {hit.Object.Shape.ShapeType}");
                        Console.WriteLine($"Hit point: {hit.Point}");
                        Console.WriteLine($"Distance: {hit.Distance:F2}");
                        Console.WriteLine($"Hit normal: {hit.Normal}");
                        
                        // Apply force to the hit object
                        hit.Object.Velocity += hit.Normal * 100f;
                        Console.WriteLine("Applied knockback force!");
                    }
                    else
                    {
                        Console.WriteLine("MISS! No objects hit in that direction");
                    }
                    break;
                case Keyboard.Key.C:
                    // Circle query test - find objects near mouse
                    float radius = 100f;
                    Console.WriteLine($"=== CIRCLE QUERY TEST (Key C) ===");
                    Console.WriteLine($"Mouse position: {MousePosition}");
                    Console.WriteLine($"Search radius: {radius}");
                    
                    var objects = physicsSystem.QueryCircle(MousePosition, radius, narrowPhase: true);
                    Console.WriteLine($"Found {objects.Count} objects within {radius} units:");
                    
                    foreach (var obj in objects)
                    {
                        float distance = Vector2.Distance(MousePosition, obj.Center);
                        Console.WriteLine($"  - {obj.Shape.ShapeType} at distance {distance:F2}");
                    }
                    break;
                case Keyboard.Key.B:
                    // Box query test - find objects in a box around mouse
                    Vector2 boxSize = new Vector2(200, 150);
                    Vector2 min = MousePosition - boxSize / 2;
                    Vector2 max = MousePosition + boxSize / 2;
                    Console.WriteLine($"=== BOX QUERY TEST (Key B) ===");
                    Console.WriteLine($"Mouse position: {MousePosition}");
                    Console.WriteLine($"Box from {min} to {max}");
                    
                    var boxObjects = physicsSystem.QueryAabb(min, max);
                    Console.WriteLine($"Found {boxObjects.Count} objects in box:");
                    
                    foreach (var obj in boxObjects)
                    {
                        Console.WriteLine($"  - {obj.Shape.ShapeType} at {obj.Center}");
                    }
                    break;
                case Keyboard.Key.L:
                    // Line of sight test - check if there's a clear path from mouse to center
                    Vector2 target = new Vector2(400, 300); // Center of screen
                    Vector2 losDirection = target - MousePosition;
                    float losDistance = losDirection.Length();
                    losDirection = Vector2.Normalize(losDirection);
                    
                    Console.WriteLine($"=== LINE OF SIGHT TEST (Key L) ===");
                    Console.WriteLine($"From: {MousePosition} to: {target}");
                    Console.WriteLine($"Distance: {losDistance:F2}");
                    
                    if (physicsSystem.Raycast(MousePosition, losDirection, losDistance, out var losHit))
                    {
                        Console.WriteLine($"BLOCKED! Hit {losHit.Object.Shape.ShapeType} at distance {losHit.Distance:F2}");
                    }
                    else
                    {
                        Console.WriteLine("CLEAR! No obstacles in the way");
                    }
                    break;
                case Keyboard.Key.Semicolon:
                    ActionTemplates.PopAndMultiply(physicsSystem);
                    break;
                case Keyboard.Key.Escape:
                    window.Close();
                    break;
                case Keyboard.Key.Left:
                    keyState.Left = true;
                    break;
                case Keyboard.Key.Right:
                    keyState.Right = true;
                    break;
                case Keyboard.Key.Up:
                    keyState.Up = true;
                    break;
                case Keyboard.Key.Down:
                    keyState.Down = true;
                    break;
                // New zoom key cases using Shift + '+' and Shift + '-'
                case Keyboard.Key.Equal:
                    if (Keyboard.IsKeyPressed(Keyboard.Key.LShift) || Keyboard.IsKeyPressed(Keyboard.Key.RShift))
                    {
                        view.Zoom(0.9f);
                    }
                    break;
                case Keyboard.Key.Hyphen:
                    if (Keyboard.IsKeyPressed(Keyboard.Key.LShift) || Keyboard.IsKeyPressed(Keyboard.Key.RShift))
                    {
                        view.Zoom(1.1f);
                    }
                    break;
            }
        }

        private void OnKeyReleased(object sender, KeyEventArgs e)
        {
            switch (e.Code)
            {
                case Keyboard.Key.Space:
                    keyState.Space = false;
                    break;
                case Keyboard.Key.Left:
                    keyState.Left = false;
                    break;
                case Keyboard.Key.Right:
                    keyState.Right = false;
                    break;
                case Keyboard.Key.Up:
                    keyState.Up = false;
                    break;
                case Keyboard.Key.Down:
                    keyState.Down = false;
                    break;
                // Add other keys if necessary.
            }
        }

        /// <summary>
        /// Returns a snapshot of the current key states.
        /// The caller can poll this method each frame to determine which keys are pressed.
        /// </summary>
        public KeyState GetKeyState()
        {
            // Return a copy so external systems cannot modify internal state.
            return new KeyState
            {
                Left = keyState.Left,
                Right = keyState.Right,
                Up = keyState.Up,
                Down = keyState.Down,
                Space = keyState.Space
            };
        }
    }
}