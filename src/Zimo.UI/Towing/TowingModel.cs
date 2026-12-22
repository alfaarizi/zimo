using System.Runtime.InteropServices;
using Zimo.Assets;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;
using Zimo.Planning.Vehicles;
using Zimo.Visualization;
using Zimo.Visualization.Primitives;

namespace Zimo.UI.Towing;

using Coupling = (BoxPrimitive LandingGearPart, ArticulatedVehicleState State);
using ModelLandingGear = (LandingGear LandingGear, Point2d Center);

/// <summary>
/// The landing gear of each model, by url, and the tugs coupled to it: an
/// object drawing a tug's model couples to the nearest towed gear that its
/// hitch, or its towbar's far end, comes near.
/// </summary>
/// <remarks>
/// The poses of the tugs and the aircraft are the state, and each coupling and
/// its hitch angles follow from them, as Unreal attaches to sockets and
/// Gazebo's detachable joints attach within reach. Pulling a tug away
/// decouples it.
/// </remarks>
public sealed class TowingModel
{
    // How near a towed gear a tug's coupling point snaps onto it, in meters.
    private const double CaptureDistance = 0.5;

    // Rounding, in meters and radians, so recoupling a coupled tug changes
    // nothing.
    private const double PoseTolerance = 1e-9;

    // The widest towing angle, for landing gear whose max is not set, as
    // coupling does not check limits.
    private const double UnsetMaxTowingAngle = 180;

    private const string TowbarPath = "towbar";

    // A towbar's tube width, in meters.
    private const double TowbarWidth = 0.15;

    // Gray, and red past the tug's max towbar angle, as colliding prisms are.
    private static readonly VisualStyle TowbarStyle = new(0x89939f, FillMode.Solid);
    private static readonly VisualStyle ExceededTowbarStyle
        = TowbarStyle with { Color = 0xc45348 };

    private readonly Dictionary<string, ModelLandingGear> _models
        = new(StringComparer.Ordinal);

    /// <summary>Incremented when a model's landing gear is set.</summary>
    public long Version { get; private set; }

    /// <summary>
    /// Sets the landing gear, if any, of the model at <paramref name="url"/>,
    /// in the model's frame, and the point of that frame drawn at its box's
    /// center.
    /// </summary>
    public void SetLandingGear(string url, LandingGear? landingGear, Point2d center)
    {
        if (landingGear is { } gear)
            _models[url] = (gear, center);
        else
            _models.Remove(url);
        Version++;
    }

    /// <summary>
    /// Moves each tug near a towed gear onto it, and sets each tug's towbar,
    /// if any, as a child part. A scene rule.
    /// </summary>
    public void CoupleTugs(Scene scene)
    {
        List<BoxPrimitive> boxes = [];
        foreach (var (box, tug, coupling) in FindTugs(scene))
        {
            var tugPose = GetFramePose(box, tug.ModelCenter);
            var towbarAngle = 0.0;
            if (coupling is { State: var state })
            {
                (tugPose, towbarAngle) = (state.TugPose, state.TowbarAngle);
                var (x, y) = tugPose.TransformPoint(tug.ModelCenter);
                AddIfChanged(box with
                {
                    Box = new(
                        new(x, y, tugPose.Theta),
                        box.Box.HalfLength,
                        box.Box.HalfWidth)
                });
            }
            if (tug.TowbarLength is not { } towbarLength)
                continue;

            // From the hitch, trailing straight behind while decoupled.
            var heading = tugPose.Theta - towbarAngle;
            var (sin, cos) = Math.SinCos(heading);
            var hitch = tugPose.TransformPoint(new(-tug.Info.HitchOffset, 0));
            var halfLength = towbarLength / 2;
            AddIfChanged(new(
                $"{box.Id}/{TowbarPath}",
                new(
                    new(
                        hitch.X - halfLength * cos,
                        hitch.Y - halfLength * sin,
                        heading),
                    halfLength,
                    TowbarWidth / 2),
                Math.Abs(double.RadiansToDegrees(towbarAngle))
                    > tug.Info.MaxTowbarAngle
                    ? ExceededTowbarStyle
                    : TowbarStyle));
        }
        scene.SetBoxes(CollectionsMarshal.AsSpan(boxes));

        // Unless only rounding would move it.
        void AddIfChanged(BoxPrimitive candidate)
        {
            if (scene.TryGetBox(candidate.Id, out var current))
            {
                var (pose, candidatePose) = (current.Box.Pose, candidate.Box.Pose);
                if (current == candidate with
                    {
                        Box = new(
                            pose,
                            candidate.Box.HalfLength,
                            candidate.Box.HalfWidth)
                    }
                    && Math.Abs(pose.X - candidatePose.X) <= PoseTolerance
                    && Math.Abs(pose.Y - candidatePose.Y) <= PoseTolerance
                    && Math.Abs(pose.Theta - candidatePose.Theta) <= PoseTolerance)
                    return;
            }
            boxes.Add(candidate);
        }
    }

    /// <summary>
    /// Finds, by the id of each landing gear part that a tug is coupled to,
    /// what its wedge draws of that tug.
    /// </summary>
    public Dictionary<string, TowingShapes> FindTowingShapes(Scene scene)
    {
        Dictionary<string, TowingShapes> shapesById = new(StringComparer.Ordinal);
        foreach (var (_, _, coupling) in FindTugs(scene))
        {
            if (coupling is not
                {
                    LandingGearPart: var landingGearPart,
                    State: var state
                })
                continue;

            var towingAngle = double.RadiansToDegrees(state.TowingAngle);
            shapesById[landingGearPart.Id] = new(
                towingAngle,
                Math.Abs(towingAngle) > landingGearPart.MaxTowingAngle);
        }
        return shapesById;
    }

    // The pose of the frame whose point center sits at the box's center, its
    // axes along the box's.
    private static Pose2d GetFramePose(BoxPrimitive box, Point2d center)
        => box.Box.Pose.TransformPose(new(-center.X, -center.Y, 0));

    // Each object drawing a tug's model, its tug, and its coupling, if any, to
    // the nearest towed gear that its hitch, or its straight towbar's far end,
    // is near. A tug's own landing gear couples nothing.
    private IEnumerable<(BoxPrimitive Box, Tug Tug, Coupling? Coupling)> FindTugs(
        Scene scene)
    {
        foreach (var box in scene.Boxes)
        {
            if (box.Style is not { Model: { } url, Display: ModelDisplayMode.Mesh }
                || !VehicleLibrary.Tugs.TryGetValue(
                    url.OriginalString,
                    out var tug))
                continue;

            var tugPose = GetFramePose(box, tug.ModelCenter);
            var couplingPoint = tugPose.TransformPoint(
                new(-tug.Info.HitchOffset - (tug.TowbarLength ?? 0), 0));
            Coupling? coupling = null;
            var nearestDistance = CaptureDistance;
            foreach (var landingGearPart in scene.Boxes)
            {
                if (landingGearPart.Style is not
                    {
                        Model: { } landingGearUrl,
                        Display: ModelDisplayMode.LandingGear
                    }
                    || VehicleLibrary.Tugs.ContainsKey(
                        landingGearUrl.OriginalString)
                    || !_models.TryGetValue(
                        landingGearUrl.OriginalString,
                        out var model))
                    continue;

                var (landingGear, center) = model;
                var modelPose = GetFramePose(landingGearPart, center);
                var distance = Point2d.Distance(
                    couplingPoint,
                    modelPose.TransformPoint(landingGear.TowedGearCenter));
                if (distance > nearestDistance)
                    continue;

                nearestDistance = distance;
                var vehicle = new ArticulatedVehicle(
                    tug.Info,
                    landingGear,
                    landingGearPart.MaxTowingAngle ?? UnsetMaxTowingAngle,
                    tug.TowbarLength);
                var aircraftPose = modelPose.TransformPose(landingGear.Pose);
                coupling = (landingGearPart, vehicle.Couple(tugPose, aircraftPose));
            }
            yield return (box, tug, coupling);
        }
    }
}