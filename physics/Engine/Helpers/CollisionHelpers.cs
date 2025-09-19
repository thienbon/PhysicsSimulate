using System;
using System.Collections.Generic;
using physics.Engine.Classes;
using physics.Engine.Objects;
using physics.Engine.Shapes;
using System.Linq;
using System.Numerics;

public static class CollisionHelpers
{
    // Computes the four corners of a rectangle (OBB) in world space.
    public static List<Vector2> GetRectangleCorners(PhysicsObject obj)
    {
        var box = (BoxPhysShape)obj.Shape;

        List<Vector2> corners = new List<Vector2>(4);
        float halfW = box.Width / 2f;
        float halfH = box.Height / 2f;

        // Define corners in local space in clockwise order.
        // The Sutherland-Hodgman algorithm expects the clip polygon to be in counterclockwise order, however, we're in
        // a coordinate system where the y-axis points down, so we define the corners in clockwise order.
        // For example, starting at the bottom-right:
        // bottom-right, bottom-left, top-left, top-right.
        Vector2[] localCorners = new Vector2[]
        {
        new Vector2( halfW, -halfH),   // bottom-right
        new Vector2(-halfW, -halfH),   // bottom-left
        new Vector2(-halfW,  halfH),   // top-left
        new Vector2( halfW,  halfH)    // top-right
        };

        float cos = (float)Math.Cos(obj.Angle);
        float sin = (float)Math.Sin(obj.Angle);
        foreach (var lc in localCorners)
        {
            // Rotate the local corner and translate to world space.
            float worldX = obj.Center.X + lc.X * cos - lc.Y * sin;
            float worldY = obj.Center.Y + lc.X * sin + lc.Y * cos;
            corners.Add(new Vector2(worldX, worldY));
        }
        return corners;
    }



    public static List<Vector2> SutherlandHodgmanClip(Vector2[] subjectPolygon, Vector2[] clipPolygon)
    {
        // Start with the subject polygon.
        List<Vector2> poly = new (subjectPolygon);
        // For each edge of the clip polygon:
        int clipCount = clipPolygon.Length;
        for (int i = 0; i < clipCount; i++)
        {
            int next = (i + 1) % clipCount;
            Vector2 clipEdgeStart = clipPolygon[i];
            Vector2 clipEdgeEnd = clipPolygon[next];
            poly = ClipEdge(poly, clipEdgeStart, clipEdgeEnd);
            if (poly.Count == 0)
                return subjectPolygon.ToList();
        }

        return poly;
    }

    /// <summary>
    /// Clips a polygon (poly) against a single clip edge defined by clipEdgeStart and clipEdgeEnd.
    /// This function implements the logic from the provided C++ code, using floats.
    /// </summary>
    private static List<Vector2> ClipEdge(List<Vector2> poly, Vector2 clipEdgeStart, Vector2 clipEdgeEnd)
    {
        List<Vector2> newPoly = new List<Vector2>();
        int polySize = poly.Count;
        if (polySize == 0)
            return newPoly;

        // Iterate over each edge of the polygon.
        for (int i = 0; i < polySize; i++)
        {
            int k = (i + 1) % polySize;
            Vector2 current = poly[i];
            Vector2 next = poly[k];

            // Compute the "position" of the points relative to the clip edge.
            // A point is considered "inside" if this value is < 0.
            float currentPos = (clipEdgeEnd.X - clipEdgeStart.X) * (current.Y - clipEdgeStart.Y)
                               - (clipEdgeEnd.Y - clipEdgeStart.Y) * (current.X - clipEdgeStart.X);
            float nextPos = (clipEdgeEnd.X - clipEdgeStart.X) * (next.Y - clipEdgeStart.Y)
                            - (clipEdgeEnd.Y - clipEdgeStart.Y) * (next.X - clipEdgeStart.X);

            // Case 1: Both points are inside.
            if (currentPos < 0 && nextPos < 0)
            {
                // Add the second point.
                newPoly.Add(next);
            }
            // Case 2: Current is outside, next is inside.
            else if (currentPos >= 0 && nextPos < 0)
            {
                // Add the intersection point and the next point.
                Vector2 intersect = ComputeIntersection(current, next, clipEdgeStart, clipEdgeEnd);
                newPoly.Add(intersect);
                newPoly.Add(next);
            }
            // Case 3: Current is inside, next is outside.
            else if (currentPos < 0 && nextPos >= 0)
            {
                // Add the intersection point only.
                Vector2 intersect = ComputeIntersection(current, next, clipEdgeStart, clipEdgeEnd);
                newPoly.Add(intersect);
            }
            // Case 4: Both are outside – add nothing.
        }
        return newPoly;
    }

    /// <summary>
    /// Computes the intersection point of the infinite lines through points s->e and cp1->cp2.
    /// This is the same as our existing ComputeIntersection, but included here for clarity.
    /// </summary>
    public static Vector2 ComputeIntersection(Vector2 s, Vector2 e, Vector2 cp1, Vector2 cp2)
    {
        Vector2 dc = cp1 - cp2;
        Vector2 dp = s - e;
        float n1 = cp1.X * cp2.Y - cp1.Y * cp2.X;
        float n2 = s.X * e.Y - s.Y * e.X;
        float denom = dc.X * dp.Y - dc.Y * dp.X;
        if (Math.Abs(denom) < 1e-6f)
            return s; // Lines are parallel; return s as fallback.
        float x = (n1 * dp.X - n2 * dc.X) / denom;
        float y = (n1 * dp.Y - n2 * dc.Y) / denom;
        return new Vector2(x, y);
    }


    // Helper: Computes the signed area of a polygon.
    // Positive area means vertices are in counter-clockwise order.
    public static float ComputeSignedArea(List<Vector2> poly)
    {
        float area = 0f;
        for (int i = 0; i < poly.Count; i++)
        {
            int j = (i + 1) % poly.Count;
            area += (poly[i].X * poly[j].Y) - (poly[j].X * poly[i].Y);
        }
        return area / 2f;
    }


    // Returns true if point p is inside the half-space defined by edge from a to b.
    // Assumes clip polygon is defined in counterclockwise order.
    public static bool IsInside(Vector2 a, Vector2 b, Vector2 p)
    {
        // Compute the cross product: if p is to the left of ab, it is inside.
        return Cross(b - a, p - a) >= 0;
    }

        // Computes the centroid (center of mass) of a polygon.
    public static Vector2 ComputeCentroid(List<Vector2> polygon)
    {
        float accumulatedArea = 0f;
        float centerX = 0f;
        float centerY = 0f;
        for (int i = 0, j = polygon.Count - 1; i < polygon.Count; j = i, i++)
        {
            float temp = polygon[j].X * polygon[i].Y - polygon[i].X * polygon[j].Y;
            accumulatedArea += temp;
            centerX += (polygon[j].X + polygon[i].X) * temp;
            centerY += (polygon[j].Y + polygon[i].Y) * temp;
        }

        // Much greater than the recommended epsilon of 1e-6, but the system becomes unstable below this
        if (Math.Abs(accumulatedArea) < 0.5f)
            return polygon[0];

        // Multiply accumulatedArea by 3 to get the proper divisor (6 * area).
        accumulatedArea *= 3f;
        return new Vector2(centerX / accumulatedArea, centerY / accumulatedArea);
    }

    // This function computes the actual contact point between two rotated rectangles.
    // It clips rectangle A's corners against rectangle B and computes the centroid of the intersection polygon.
    public static void UpdateContactPoint(ref Manifold m)
    {
        Vector2[] polyA = m.A.Shape.GetTransformedVertices(m.A.Center, m.A.Angle);
        Vector2[] polyB = m.B.Shape.GetTransformedVertices(m.B.Center, m.B.Angle);

        List<Vector2> intersection = SutherlandHodgmanClip(polyA, polyB);
        if (intersection.Count == 0)
        {
            // Fallback: use midpoint between centers.
            m.ContactPoint = (m.A.Center + m.B.Center) * 0.5f;
        }
        else
        {
            m.ContactPoint = ComputeCentroid(intersection);
        }
    }

    // Helper: 2D cross product returning a scalar.
    public static float Cross(Vector2 a, Vector2 b)
    {
        return a.X * b.Y - a.Y * b.X;
    }

    public static bool RayAabb(Vector2 p, Vector2 dir, float maxDist, physics.Engine.Structs.AABB aabb, out float tHit)
    {
        tHit = float.MaxValue;
        float tmin = 0f;
        float tmax = maxDist;

        // X
        if (Math.Abs(dir.X) < 1e-6f)
        {
            if (p.X < aabb.Min.X || p.X > aabb.Max.X) return false;
        }
        else
        {
            float inv = 1f / dir.X;
            float t1 = (aabb.Min.X - p.X) * inv;
            float t2 = (aabb.Max.X - p.X) * inv;
            if (t1 > t2) { float tmp = t1; t1 = t2; t2 = tmp; }
            tmin = Math.Max(tmin, t1);
            tmax = Math.Min(tmax, t2);
            if (tmin > tmax) return false;
        }

        // Y
        if (Math.Abs(dir.Y) < 1e-6f)
        {
            if (p.Y < aabb.Min.Y || p.Y > aabb.Max.Y) return false;
        }
        else
        {
            float inv = 1f / dir.Y;
            float t1 = (aabb.Min.Y - p.Y) * inv;
            float t2 = (aabb.Max.Y - p.Y) * inv;
            if (t1 > t2) { float tmp = t1; t1 = t2; t2 = tmp; }
            tmin = Math.Max(tmin, t1);
            tmax = Math.Min(tmax, t2);
            if (tmin > tmax) return false;
        }

        if (tmax < 0f) return false;
        tHit = tmin >= 0f ? tmin : tmax;
        return tHit >= 0f && tHit <= maxDist;
    }

    // Segment vs circle; returns t along ray dir if hit
    public static bool RayCircle(Vector2 p, Vector2 dir, float maxDist, Vector2 center, float radius, out float t)
    {
        t = float.MaxValue;
        Vector2 m = p - center;
        float b = Vector2.Dot(m, dir);
        float c = Vector2.Dot(m, m) - radius * radius;
        if (c > 0f && b > 0f) return false; // ray pointing away
        float discr = b * b - c;
        if (discr < 0f) return false;
        float tLocal = -b - (float)Math.Sqrt(discr);
        if (tLocal < 0f) tLocal = 0f;
        if (tLocal > maxDist) return false;
        t = tLocal;
        return true;
    }

    // Segment vs segment intersection. Returns t on ray p->p+dir*maxDist and u on edge a->b
    public static bool RaySegment(Vector2 p, Vector2 dir, float maxDist, Vector2 a, Vector2 b, out float t, out float u)
    {
        t = 0f; u = 0f;
        Vector2 v = b - a;
        float denom = Cross(dir, v);
        if (Math.Abs(denom) < 1e-6f) return false;
        Vector2 ap = a - p;
        t = Cross(ap, v) / denom;
        u = Cross(ap, dir) / denom;
        if (t >= 0f && t <= maxDist && u >= 0f && u <= 1f) return true;
        return false;
    }

    // Ray vs polygon by testing edges; vertices must be in world space order
    public static bool RayPolygon(Vector2 p, Vector2 dir, float maxDist, Vector2[] vertices, out float t, out Vector2 normal)
    {
        t = float.MaxValue; normal = default;
        bool hit = false;
        for (int i = 0; i < vertices.Length; i++)
        {
            Vector2 a = vertices[i];
            Vector2 b = vertices[(i + 1) % vertices.Length];
            if (RaySegment(p, dir, maxDist, a, b, out float ti, out float u))
            {
                if (ti < t)
                {
                    t = ti;
                    Vector2 edge = b - a;
                    Vector2 n = new Vector2(-edge.Y, edge.X);
                    float len = (float)Math.Sqrt(n.X * n.X + n.Y * n.Y);
                    if (len > 1e-6f) n /= len;
                    normal = n;
                    hit = true;
                }
            }
        }
        return hit;
    }
}
