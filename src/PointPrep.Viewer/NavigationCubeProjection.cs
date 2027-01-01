using System.Numerics;
using Avalonia;

namespace PointPrep.Viewer;

/// <summary>A side of the cube: the view from the direction of that axis.</summary>
public enum CubeFace { PositiveX, NegativeX, PositiveY, NegativeY, PositiveZ, NegativeZ }

public enum CubeArrowDirection { Up, Right, Down, Left }

/// <param name="Target">The face that the arrow turns to the front.</param>
public sealed record CubeArrow(CubeArrowDirection Direction, CubeFace Target, Vector2 Center, float Size)
{
    public bool Contains(Vector2 p) => Math.Abs(p.X - Center.X) <= Size / 2 && Math.Abs(p.Y - Center.Y) <= Size / 2;
}

/// <param name="Corners">On the screen, in order around the face.</param>
/// <param name="Normal">In the coordinates of the camera: Z is towards the viewer.</param>
/// <param name="TextureTransform">From a square with sides of <see cref="TextureSize"/> to the face on the screen.</param>
public sealed record CubeFaceShape(CubeFace Face, Vector2[] Corners, Vector3 Normal, Matrix TextureTransform)
{
    public const double TextureSize = 100;

    /// <param name="inset">Points closer than this to an edge are not inside.</param>
    public bool Contains(Vector2 point, float inset = 0)
    {
        int sign = 0;
        for (int i = 0; i < Corners.Length; i++)
        {
            Vector2 edge = Corners[(i + 1) % Corners.Length] - Corners[i], to = point - Corners[i];
            float cross = edge.X * to.Y - edge.Y * to.X;
            if (edge.LengthSquared() < 1e-8f || Math.Abs(cross) < inset * edge.Length()) return false;
            int s = Math.Sign(cross);
            if (s != 0 && sign != 0 && s != sign) return false;
            if (s != 0) sign = s;
        }
        return true;
    }
}

/// <summary>
/// A small cube in perspective, turned like the view. Z is up and the front is −Y.
/// </summary>
public static class NavigationCubeProjection
{
    // The cube is 2 units wide and always in front of this camera: zoom and projection of the view do not change it.
    private const float CameraDistance = 8;
    private static readonly CubeFace[] AllFaces = Enum.GetValues<CubeFace>();

    public static Vector3 Normal(CubeFace face) => face switch
    {
        CubeFace.PositiveX => Vector3.UnitX,
        CubeFace.NegativeX => -Vector3.UnitX,
        CubeFace.PositiveY => Vector3.UnitY,
        CubeFace.NegativeY => -Vector3.UnitY,
        CubeFace.PositiveZ => Vector3.UnitZ,
        _ => -Vector3.UnitZ,
    };

    /// <summary>English in every language, as in CAD programs.</summary>
    public static string Label(CubeFace face) => face switch
    {
        CubeFace.PositiveX => "RIGHT",
        CubeFace.NegativeX => "LEFT",
        CubeFace.PositiveY => "BACK",
        CubeFace.NegativeY => "FRONT",
        CubeFace.PositiveZ => "TOP",
        _ => "BOTTOM",
    };

    /// <summary>The faces that the viewer sees, at most three.</summary>
    /// <param name="rotation">From the scene to the camera, see <see cref="OrbitCamera.Rotation"/>.</param>
    public static IReadOnlyList<CubeFaceShape> Faces(Matrix4x4 rotation, double width, double height)
    {
        if (!(width > 0 && height > 0)) return [];
        var center = new Vector2((float)width / 2, (float)height / 2);
        float scale = (float)Math.Min(width, height) * 0.26f;
        var faces = new List<CubeFaceShape>(3);
        foreach (var face in AllFaces)
        {
            var normal = Normal(face);
            var turned = Vector3.TransformNormal(normal, rotation);
            // In perspective a face can be hidden although it is turned slightly towards the viewer.
            if (turned.Z * CameraDistance <= 1.0001f) continue;
            // Up in the text: +Z on the sides; on the top and the bottom so that it is upright when seen from LookFrom.
            var up = normal.Z == 0 ? Vector3.UnitZ : Vector3.UnitY * normal.Z;
            var right = Vector3.Cross(up, normal);
            faces.Add(new(face, [Project(normal - right - up), Project(normal + right - up), Project(normal + right + up), Project(normal - right + up)],
                turned, Texture(normal - right + up, right, -up)));
        }
        return faces;

        Vector2 Project(Vector3 p)
        {
            var q = Vector3.TransformNormal(p, rotation);
            return center + new Vector2(q.X, -q.Y) * (scale * CameraDistance / (CameraDistance - q.Z));
        }

        // Homogeneous: both coordinates are divided by the depth, so the text follows the perspective of the face.
        Matrix Texture(Vector3 topLeft, Vector3 right, Vector3 down)
        {
            var origin = Vector3.TransformNormal(topLeft, rotation);
            var h = Vector3.TransformNormal(right, rotation) * (2 / (float)CubeFaceShape.TextureSize);
            var v = Vector3.TransformNormal(down, rotation) * (2 / (float)CubeFaceShape.TextureSize);
            float depth = CameraDistance - origin.Z, f = scale * CameraDistance;
            return new(
                f * h.X - center.X * h.Z, -f * h.Y - center.Y * h.Z, -h.Z,
                f * v.X - center.X * v.Z, -f * v.Y - center.Y * v.Z, -v.Z,
                f * origin.X + center.X * depth, -f * origin.Y + center.Y * depth, depth);
        }
    }

    public static CubeFace? HitTest(IReadOnlyList<CubeFaceShape> faces, Vector2 p) => faces.FirstOrDefault(f => f.Contains(p, inset: 2))?.Face;

    /// <summary>Only when a face is seen straight on: an arrow on each side turns the face on that side to the front.</summary>
    public static IReadOnlyList<CubeArrow> Arrows(Matrix4x4 rotation, IReadOnlyList<CubeFaceShape> faces, double width, double height)
    {
        if (faces.FirstOrDefault(f => f.Normal.Z > 0.99999f && Math.Abs(f.Normal.X) < 0.0001f && Math.Abs(f.Normal.Y) < 0.0001f) is not { } front) return [];
        float w = (float)width, h = (float)height;
        float besides = front.Corners.Min(p => Math.Min(p.X, w - p.X)), above = front.Corners.Min(p => Math.Min(p.Y, h - p.Y));
        var arrows = new List<CubeArrow>(4);
        foreach (var direction in Enum.GetValues<CubeArrowDirection>())
        {
            var (toward, space, center) = direction switch
            {
                CubeArrowDirection.Up => (Vector3.UnitY, above, new Vector2(w / 2, above / 2)),
                CubeArrowDirection.Right => (Vector3.UnitX, besides, new Vector2(w - besides / 2, h / 2)),
                CubeArrowDirection.Down => (-Vector3.UnitY, above, new Vector2(w / 2, h - above / 2)),
                _ => (-Vector3.UnitX, besides, new Vector2(besides / 2, h / 2)),
            };
            float size = Math.Min(24, space - 4);
            if (size < 8) continue;
            arrows.Add(new(direction, AllFaces.MaxBy(f => Vector3.Dot(Vector3.TransformNormal(Normal(f), rotation), toward)), center, size));
        }
        return arrows;
    }
}
