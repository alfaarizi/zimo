using System.Runtime.InteropServices;
using Zimo.Assets;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;
using Zimo.Planning.Vehicles;
using Zimo.Visualization;
using Zimo.Visualization.Primitives;

namespace Zimo.UI.Towing;

using Coupling = (
    BoxPrimitive LandingGearPart,
    ArticulatedVehicle Vehicle,
    ArticulatedVehicleState State);
using DrivenVehicle = (
    DriveHandle Handle,
    Func<double, double, IEnumerable<BoxPrimitive>> Move);
using ModelLandingGear = (LandingGear LandingGear, Point2d Center);

/// <summary>
/// The landing gear of each model, by url, the tugs coupled to it, and the
/// driving of tugs and aircraft: an object drawing a tug's model couples to the
/// nearest towed gear that its hitch, or its towbar's far end, comes near.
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

    // An aircraft's drive handle's length, in meters, about a coupled Mototok
    // TWIN 7500's.
    private const double AircraftDriveHandleLength = 5.2;

    // A tug's drive handle's length, in tug lengths, past its towbar, if any.
    private const double DriveHandleToTugLengthRatio = 2;

    // The longest move of a drive handle's tip integrated at once, in meters,
    // well within RK4's half-millimeter accuracy at half-meter steps.
    private const double MaxDriveStep = 0.1;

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
                AddIfChanged(PlaceTug(box, tug, tugPose));
            }
            // Trailing straight behind while decoupled.
            if (tug.TowbarLength is { } towbarLength)
                AddIfChanged(PlaceTowbar(
                    box.Id, tug.Info, tugPose, towbarAngle, towbarLength));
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

    /// <summary>
    /// Gets the drive handle of the vehicle of the object at
    /// <paramref name="id"/>, if any: the tug it is, or for an aircraft, the
    /// tug coupled to it, else the aircraft.
    /// </summary>
    public DriveHandle? GetDriveHandle(Scene scene, string? id)
        => id is not null && TryFindDrivenVehicle(scene, id, out var vehicle)
            ? vehicle.Handle
            : null;

    /// <summary>
    /// Drives the vehicle of the object at <paramref name="id"/> so its drive
    /// handle's tip follows <paramref name="target"/>, as a step of a drag.
    /// </summary>
    /// <remarks>
    /// Turns the handle toward the target, within its range, and pulls it as
    /// far as the target lies beyond its length, by the vehicle's motion
    /// model: an Ackermann tug rolls along the arc that its steering sets, a
    /// differential-drive tug rotates in place toward a target within a
    /// quarter turn of straight ahead, then rolls straight, and an aircraft
    /// alone rolls about its main gear as its towed gear rolls along the
    /// handle, at a towing angle. A target swung past the handle's range
    /// turns it no further and drives nothing, and one behind it only pushes.
    /// A coupled tug holds a hitch angle at its limit, steering as little as
    /// needed within its own, as a driver would, and from past one, where the
    /// gizmo can leave it, moves no further past.
    /// </remarks>
    public void Drive(Scene scene, string id, Point2d target)
    {
        if (!TryFindDrivenVehicle(scene, id, out var vehicle))
            return;

        var ((pose, length, minAngle, maxAngle, canRotateInPlace), move)
            = vehicle;
        var (x, y) = pose.InverseTransformPoint(target);
        var bearing = Math.Atan2(y, x);
        // One that rotates in place turns only toward a target within a
        // quarter turn ahead, so held at a limit, it never turns the other way
        // round.
        var angle = canRotateInPlace && Math.Abs(bearing) > Math.PI / 2
            ? 0
            : Math.Clamp(
                bearing,
                double.DegreesToRadians(minAngle),
                double.DegreesToRadians(maxAngle));
        var pull = double.Hypot(x, y) - length;
        if (Math.Cos(bearing - angle) < 0)
            pull = Math.Min(pull, 0);
        // Unless only rounding would move it.
        if (Math.Abs(pull) > PoseTolerance
            || (canRotateInPlace && Math.Abs(angle) > PoseTolerance))
            scene.SetBoxes([.. move(angle, pull)]);
    }

    // The pose of the frame whose point center sits at the box's center, its
    // axes along the box's.
    private static Pose2d GetFramePose(BoxPrimitive box, Point2d center)
        => box.Box.Pose.TransformPose(new(-center.X, -center.Y, 0));

    // A tug's box with its base link at the pose, built from its angle, as
    // storage reads it back.
    private static BoxPrimitive PlaceTug(BoxPrimitive box, Tug tug, Pose2d tugPose)
    {
        var (x, y) = tugPose.TransformPoint(tug.ModelCenter);
        return box with
        {
            Box = new(
                new(x, y, tugPose.Theta),
                box.Box.HalfLength,
                box.Box.HalfWidth)
        };
    }

    // A tug's towbar part, from its hitch at the towbar angle, red past the
    // tug's max towbar angle.
    private static BoxPrimitive PlaceTowbar(
        string tugId,
        TugInfo info,
        Pose2d tugPose,
        double towbarAngle,
        double towbarLength)
    {
        var heading = tugPose.Theta - towbarAngle;
        var (sin, cos) = Math.SinCos(heading);
        var hitch = tugPose.TransformPoint(new(-info.HitchOffset, 0));
        var halfLength = towbarLength / 2;
        return new(
            GetTowbarId(tugId),
            new(
                new(
                    hitch.X - halfLength * cos,
                    hitch.Y - halfLength * sin,
                    heading),
                halfLength,
                TowbarWidth / 2),
            Math.Abs(double.RadiansToDegrees(towbarAngle)) > info.MaxTowbarAngle
                ? ExceededTowbarStyle
                : TowbarStyle);
    }

    // The id of a tug's towbar part.
    private static string GetTowbarId(string tugId) => $"{tugId}/{TowbarPath}";

    // The state after a travel along an arc of a turn, in steps that move the
    // tip of a handle of the length at most MaxDriveStep, each turning as near
    // the turn as the vehicle's limits allow, up to where none does.
    private static ArticulatedVehicleState PropagateWithinLimits(
        ArticulatedVehicle vehicle,
        ArticulatedVehicleState state,
        double travel,
        double turn,
        double handleLength)
    {
        var stepCount = Math.Max(
            (int)Math.Ceiling(
                Math.Max(Math.Abs(travel), handleLength * Math.Abs(turn))
                    / MaxDriveStep),
            1);
        var step = 1.0 / stepCount;
        var isWithinLimits = vehicle.IsWithinLimits(state);
        for (var stepIndex = 0; stepIndex < stepCount; stepIndex++)
        {
            if (vehicle.EnforceLimits(state, step, travel, turn)
                is not { } yawRate)
                break;

            var nextState = vehicle.Propagate(
                state, step, travel, yawRate, yawRate, yawRate);
            var isNextWithinLimits = vehicle.IsWithinLimits(nextState);
            if (isWithinLimits && !isNextWithinLimits)
                break;
            (state, isWithinLimits) = (nextState, isNextWithinLimits);
        }
        return state;
    }

    // The object at id, with its parts, moved rigidly as a pose moves from
    // before to after.
    private static IEnumerable<BoxPrimitive> MoveSubtree(
        Scene scene,
        string id,
        Pose2d before,
        Pose2d after)
        => scene.Boxes
            .Where(box => ScenePath.GetAncestorsAndSelf(box.Id).Contains(id))
            .Select(box => box with
            {
                Box = new(
                    box.Box.Pose.MoveWith(before, after),
                    box.Box.HalfLength,
                    box.Box.HalfWidth)
            });

    // The aircraft of a landing gear part: its parent, or itself at the top.
    private static string GetAircraftId(BoxPrimitive landingGearPart)
        => ScenePath.GetParent(landingGearPart.Id) is { Length: > 0 } parentId
            ? parentId
            : landingGearPart.Id;

    // Each object drawing a tug's model, its tug, and its coupling, if any, to
    // the nearest towed gear that its hitch, or its towbar's far end, is near:
    // where the towbar pivots to, as its part lies, or straight behind, as it
    // trails while decoupled. A tug's own landing gear couples nothing.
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
            var hitch = tugPose.TransformPoint(new(-tug.Info.HitchOffset, 0));
            var (couplingPoint, straightCouplingPoint) = (hitch, hitch);
            if (tug.TowbarLength is { } towbarLength)
            {
                straightCouplingPoint = GetTowbarEnd(tugPose.Theta);
                couplingPoint = scene.TryGetBox(GetTowbarId(box.Id), out var towbar)
                    ? GetTowbarEnd(towbar.Box.Pose.Theta)
                    : straightCouplingPoint;

                Point2d GetTowbarEnd(double heading)
                {
                    var (sin, cos) = Math.SinCos(heading);
                    return hitch - towbarLength * new Point2d(cos, sin);
                }
            }
            Coupling? coupling = null;
            var nearestDistance = CaptureDistance;
            foreach (var landingGearPart in scene.Boxes)
            {
                if (!TryGetLandingGear(
                    landingGearPart,
                    out var landingGear,
                    out var modelPose))
                    continue;

                var towedGear = modelPose.TransformPoint(
                    landingGear.TowedGearCenter);
                var distance = Math.Min(
                    Point2d.Distance(couplingPoint, towedGear),
                    Point2d.Distance(straightCouplingPoint, towedGear));
                if (distance > nearestDistance)
                    continue;

                nearestDistance = distance;
                var vehicle = new ArticulatedVehicle(
                    tug.Info,
                    landingGear,
                    landingGearPart.MaxTowingAngle ?? UnsetMaxTowingAngle,
                    tug.TowbarLength);
                var aircraftPose = modelPose.TransformPose(landingGear.Pose);
                coupling = (
                    landingGearPart,
                    vehicle,
                    vehicle.Couple(tugPose, aircraftPose));
            }
            yield return (box, tug, coupling);
        }
    }

    // The landing gear of a landing gear part and its model's pose, once the
    // model's landing gear is set. A tug's own landing gear has none.
    private bool TryGetLandingGear(
        BoxPrimitive part,
        out LandingGear landingGear,
        out Pose2d modelPose)
    {
        (landingGear, modelPose) = (default, default);
        if (part.Style is not
            {
                Model: { } url,
                Display: ModelDisplayMode.LandingGear
            }
            || VehicleLibrary.Tugs.ContainsKey(url.OriginalString)
            || !_models.TryGetValue(url.OriginalString, out var model))
            return false;

        landingGear = model.LandingGear;
        modelPose = GetFramePose(part, model.Center);
        return true;
    }

    // The vehicle of the object at id: a tug, with the aircraft coupled to it,
    // if any, or else an aircraft alone, rolling about its main gear and
    // steered by its towed gear within the max towing angle. Its drive
    // handle, and how pulling the handle, turned by an angle, moves the
    // scene's boxes.
    private bool TryFindDrivenVehicle(
        Scene scene,
        string id,
        out DrivenVehicle drivenVehicle)
    {
        foreach (var (box, tug, coupling) in FindTugs(scene))
        {
            var landingGearId = coupling?.LandingGearPart.Id;
            if (box.Id != id
                && landingGearId != id
                && (landingGearId is null
                    || ScenePath.GetParent(landingGearId) != id))
                continue;

            var tugPose = GetFramePose(box, tug.ModelCenter);
            var info = tug.Info;
            var towbarLength = tug.TowbarLength ?? 0;
            // From where it holds the towed gear, or would: its towbar's far
            // end, if any, or its hitch.
            var (x, y) = tugPose
                .TransformPose(
                    new(-info.HitchOffset, 0, -(coupling?.State.TowbarAngle ?? 0)))
                .TransformPoint(new(-towbarLength, 0));
            var tugLength = 2 * box.Box.HalfLength;
            var length = DriveHandleToTugLengthRatio * tugLength + towbarLength;
            var isAckermann = info.MotionModel == MotionModel.Ackermann;
            // A differential-drive tug rotates in place, any way, or while
            // coupled, as far as the hitch angle that it turns stays within
            // its limit.
            var (minAngle, maxAngle) = isAckermann
                ? (-info.MaxSteerAngle, info.MaxSteerAngle)
                : (-180.0, 180.0);
            if (!isAckermann
                && coupling is
                {
                    Vehicle: var coupledVehicle,
                    State: var coupledState
                })
            {
                var (hitchAngle, maxHitchAngle)
                    = info.MaxTowbarAngle is { } maxTowbarAngle
                        ? (coupledState.TowbarAngle, maxTowbarAngle)
                        : (coupledState.TowingAngle, coupledVehicle.MaxTowingAngle);
                var degrees = double.RadiansToDegrees(
                    Math.IEEERemainder(hitchAngle, Math.Tau));
                (minAngle, maxAngle) = (
                    Math.Clamp(-maxHitchAngle - degrees, -180, 0),
                    Math.Clamp(maxHitchAngle - degrees, 0, 180));
            }
            drivenVehicle = (
                new(
                    new(x, y, tugPose.Theta),
                    length,
                    minAngle,
                    maxAngle,
                    !isAckermann),
                Move);
            return true;

            // By its motion model, with the aircraft coupled to it, if any:
            // along the arc that its steering sets, or rotating in place to
            // the angle, then straight.
            IEnumerable<BoxPrimitive> Move(double angle, double pull)
            {
                var (rotation, turn) = isAckermann
                    ? (0.0, pull * Math.Tan(angle) / info.Wheelbase)
                    : (angle, 0.0);
                if (coupling is not
                    {
                        LandingGearPart: var landingGearPart,
                        Vehicle: var vehicle,
                        State: var state
                    })
                    return MoveTug(
                        tugPose.MoveAlongArc(0, rotation).MoveAlongArc(pull, turn),
                        0);

                var aircraftPose = vehicle.GetAircraftPose(state);
                if (rotation != 0)
                    state = PropagateWithinLimits(
                        vehicle, state, 0, rotation, length);
                if (pull != 0)
                    state = PropagateWithinLimits(
                        vehicle, state, pull, turn, length);
                return
                [
                    .. MoveTug(state.TugPose, state.TowbarAngle),
                    .. MoveSubtree(
                        scene,
                        GetAircraftId(landingGearPart),
                        aircraftPose,
                        vehicle.GetAircraftPose(state))
                ];
            }

            // With its parts, built from its angle, and its towbar, if any, at
            // the towbar angle, so it stays on the gear that it holds.
            IEnumerable<BoxPrimitive> MoveTug(Pose2d movedPose, double towbarAngle)
                => MoveSubtree(scene, box.Id, tugPose, movedPose).Select(part =>
                    part.Id == box.Id
                        ? PlaceTug(box, tug, movedPose)
                        : tug.TowbarLength is { } towbarLength
                            && part.Id == GetTowbarId(box.Id)
                            ? PlaceTowbar(
                                box.Id,
                                info,
                                movedPose,
                                towbarAngle,
                                towbarLength)
                            : part);
        }

        foreach (var part in scene.Boxes)
        {
            if ((part.Id != id && ScenePath.GetParent(part.Id) != id)
                || !TryGetLandingGear(part, out var landingGear, out var modelPose))
                continue;

            var aircraftPose = modelPose.TransformPose(landingGear.Pose);
            var wheelbase = landingGear.Wheelbase;
            var maxTowingAngle = part.MaxTowingAngle ?? UnsetMaxTowingAngle;
            drivenVehicle = (
                new(
                    aircraftPose.TransformPose(new(wheelbase, 0, 0)),
                    AircraftDriveHandleLength,
                    -maxTowingAngle,
                    maxTowingAngle,
                    false),
                // As the towed gear leads, at a towing angle, as the chain
                // model's leading unit.
                (angle, pull) => MoveSubtree(
                    scene,
                    GetAircraftId(part),
                    aircraftPose,
                    aircraftPose.MoveAlongArc(
                        pull * Math.Cos(angle),
                        pull * Math.Sin(angle) / wheelbase)));
            return true;
        }

        drivenVehicle = default;
        return false;
    }
}