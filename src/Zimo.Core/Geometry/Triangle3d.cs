using Zimo.Core.Numerics;

namespace Zimo.Core.Geometry;

/// <summary>Represents a triangle in 3D space.</summary>
public readonly record struct Triangle3d(Point3d A, Point3d B, Point3d C);