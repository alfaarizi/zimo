using Zimo.Core.Numerics;

namespace Zimo.Visualization.Primitives;

public sealed record BoxPrimitive(
    string Id,
    Obb2d Box,
    VisualStyle Style)
{
    /// <summary>
    /// Returns the pose of the frame of the model drawn in the box's place, as
    /// the model's <paramref name="boundsCenter"/> sits on the box's center.
    /// </summary>
    public Pose2d GetModelPose(Point2d boundsCenter)
        => Box.Pose.TransformPose(new(-boundsCenter.X, -boundsCenter.Y, 0));
}