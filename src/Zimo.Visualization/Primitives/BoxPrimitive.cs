using Zimo.Core.Numerics;

namespace Zimo.Visualization.Primitives;

public sealed record BoxPrimitive(
    string Id,
    Obb2d Box,
    VisualStyle Style)
{
    /// <summary>
    /// Returns the pose of the frame of the model drawn in the box's place, as
    /// the center of the model's bounds sits on the box's.
    /// </summary>
    public Pose2d GetModelPose()
        => Box.Pose.TransformPose(
            new(-Style.ModelBoundsCenter.X, -Style.ModelBoundsCenter.Y, 0));
}