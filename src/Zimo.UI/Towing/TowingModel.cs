using System.Diagnostics.CodeAnalysis;
using System.Runtime.InteropServices;
using Zimo.Core.Numerics;
using Zimo.Planning.Vehicles;
using Zimo.Visualization;
using Zimo.Visualization.Primitives;

namespace Zimo.UI.Towing;

using AircraftDescription = VehicleDescription<AircraftInfo>;
using Coupling = (
    string AircraftId,
    ArticulatedVehicle Vehicle,
    ArticulatedVehicleState State);
using DrivenVehicle = (
    DriveHandle Handle,
    Func<double, double, IEnumerable<BoxPrimitive>> Move);
using TugDescription = VehicleDescription<TugInfo>;

/// <summary>Manages tug coupling and vehicle motion in the scene.</summary>
/// <remarks>
/// Model URLs identify vehicles. The current poses determine couplings and
/// articulation angles. Moving a tug beyond capture range releases it. Based on
/// Unreal sockets and Gazebo detachable joints.
/// </remarks>
public sealed class TowingModel
{
    // How near a towed gear a tug's coupling point snaps onto it, in meters.
    private const double CaptureDistance = 0.5;

    // Rounding, in meters and radians, so recoupling a coupled tug changes
    // nothing.
    private const double PoseTolerance = 1e-9;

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

    // An object drawing one of these models is that vehicle, as its url names
    // the model's content.
    private readonly Dictionary<string, TugDescription> _tugDescriptionsByUrl
        = LoadDescriptions(
            VehicleDescriptionLoader.LoadTugDescription,
            "lektro_ap8800sda_ez",
            "mototok_twin_7500_ng",
            "eagle_ett_12");
    private readonly Dictionary<string, AircraftDescription>
        _aircraftDescriptionsByUrl
        = LoadDescriptions(
            VehicleDescriptionLoader.LoadAircraftDescription,
            "cessna_172",
            "dassault_falcon_7x",
            "pilatus_pc_24",
            "piper_pa_23_250");

    private readonly Dictionary<string, Point2d> _boundsCentersByUrl
        = new(StringComparer.Ordinal);

    /// <summary>Incremented when a model's bounds center is set.</summary>
    public long Version { get; private set; }

    /// <summary>
    /// Sets the point of the frame of the model at <paramref name="url"/> that
    /// is drawn at its box's center. Until set, the model's vehicles stay put.
    /// </summary>
    public void SetBoundsCenter(string url, Point2d boundsCenter)
    {
        _boundsCentersByUrl[url] = boundsCenter;
        Version++;
    }

    /// <summary>
    /// Moves each tug near a towed gear onto it, with its parts, and sets each
    /// tug's towbar, if any, as a child part. A scene rule.
    /// </summary>
    public void CoupleTugs(Scene scene)
    {
        List<BoxPrimitive> boxes = [];
        foreach (var (box, description, tugPose, coupling) in FindTugs(scene))
        {
            // Trailing straight behind while decoupled.
            var (movedPose, towbarAngle) = coupling is { State: var state }
                ? (state.TugPose, state.TowbarAngle)
                : (tugPose, 0.0);
            foreach (var part in MoveTug(
                scene, box, description, tugPose, movedPose, towbarAngle))
                AddIfChanged(part);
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
    /// Gets the drive handle of the vehicle of the object at
    /// <paramref name="id"/> or that it is part of, if any: a tug, or for an
    /// aircraft, the tug coupled to it, else the aircraft.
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
    /// A coupled tug holds an articulation angle at its limit, steering as little as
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

    // The descriptions of the vehicles' packages, embedded in this assembly, by
    // their models' urls.
    private static Dictionary<string, VehicleDescription<TInfo>>
        LoadDescriptions<TInfo>(
            Func<string, string, VehicleDescription<TInfo>> load,
            params string[] vehicleNames)
    {
        return vehicleNames
            .Select(name => load(
                ReadResource($"{name}_description/vehicle_info.param.yaml"),
                ReadResource($"{name}_description/vehicle.urdf")))
            .ToDictionary(
                description => description.VisualMeshFilename,
                StringComparer.Ordinal);

        static string ReadResource(string name)
        {
            using var reader = new StreamReader(
                typeof(TowingModel).Assembly.GetManifestResourceStream(name)!);
            return reader.ReadToEnd();
        }
    }

    // A tug's towbar part, from its hitch at the towbar angle, red past the
    // tug's max towbar angle.
    private static BoxPrimitive PlaceTowbar(
        string tugId,
        TugInfo info,
        Pose2d tugPose,
        double towbarAngle,
        double towbarLength)
        => new(
            GetTowbarId(tugId),
            new(
                info.GetTowbarPose(tugPose, towbarAngle),
                towbarLength / 2,
                TowbarWidth / 2),
            info.IsTowbarAngleWithinLimits(towbarAngle)
                ? TowbarStyle
                : ExceededTowbarStyle);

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
        var isWithinLimits = vehicle.AreArticulationAnglesWithinLimits(state);
        for (var stepIndex = 0; stepIndex < stepCount; stepIndex++)
        {
            if (vehicle.LimitYawRate(state, step, travel, turn)
                is not { } yawRate)
                break;

            var nextState = vehicle.Propagate(
                state, step, travel, yawRate, yawRate, yawRate);
            var isNextWithinLimits
                = vehicle.AreArticulationAnglesWithinLimits(nextState);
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

    // Each object drawing a tug's model, its description and pose, and its
    // coupling, if any, to the nearest towed gear that its hitch, or its
    // towbar's far end, is near. That end lies where its part does, or straight
    // behind, as it trails while decoupled.
    private IEnumerable<(
        BoxPrimitive Box,
        TugDescription Description,
        Pose2d TugPose,
        Coupling? Coupling)> FindTugs(Scene scene)
    {
        foreach (var box in scene.Boxes)
        {
            if (!TryGetVehicle(
                box,
                _tugDescriptionsByUrl,
                out var description,
                out var tugPose))
                continue;

            var info = description.Info;
            var straightCouplingPoint = info.GetCouplingPoint(tugPose, 0);
            var couplingPoint
                = scene.TryGetBox(GetTowbarId(box.Id), out var towbar)
                    ? info.GetCouplingPoint(
                        tugPose,
                        tugPose.Theta - towbar.Box.Pose.Theta)
                    : straightCouplingPoint;
            Coupling? coupling = null;
            var nearestDistance = CaptureDistance;
            foreach (var aircraftBox in scene.Boxes)
            {
                if (!TryGetVehicle(
                    aircraftBox,
                    _aircraftDescriptionsByUrl,
                    out var aircraftDescription,
                    out var aircraftPose))
                    continue;

                var towedGear
                    = aircraftDescription.Info.GetCouplingPoint(aircraftPose);
                var distance = Math.Min(
                    Point2d.Distance(couplingPoint, towedGear),
                    Point2d.Distance(straightCouplingPoint, towedGear));
                if (distance > nearestDistance)
                    continue;

                nearestDistance = distance;
                var vehicle = new ArticulatedVehicle(info, aircraftDescription.Info);
                coupling = (
                    aircraftBox.Id,
                    vehicle,
                    vehicle.Couple(tugPose, aircraftPose));
            }
            yield return (box, description, tugPose, coupling);
        }
    }

    // The description and base link pose of the vehicle whose model the box
    // draws, if any, once its bounds center is set. A part of its collider is
    // not the vehicle.
    private bool TryGetVehicle<TInfo>(
        BoxPrimitive box,
        Dictionary<string, VehicleDescription<TInfo>> descriptionsByUrl,
        [NotNullWhen(true)] out VehicleDescription<TInfo>? description,
        out Pose2d vehiclePose)
    {
        (description, vehiclePose) = (null, default);
        if (box.Style is not { Model: { } url, Display: ModelDisplayMode.Mesh }
            || !descriptionsByUrl.TryGetValue(url.OriginalString, out description)
            || !_boundsCentersByUrl.TryGetValue(
                url.OriginalString, out var boundsCenter))
            return false;

        vehiclePose = description.GetVehiclePose(box.GetModelPose(boundsCenter));
        return true;
    }

    // A tug's box with its base link at the pose, built from its angle, as
    // storage reads it back.
    private BoxPrimitive PlaceTug(
        BoxPrimitive box,
        TugDescription description,
        Pose2d tugPose)
    {
        var modelPose = tugPose.TransformPose(description.VisualMeshOrigin);
        var (x, y) = modelPose.TransformPoint(
            _boundsCentersByUrl[description.VisualMeshFilename]);
        return box with
        {
            Box = new(
                new(x, y, modelPose.Theta),
                box.Box.HalfLength,
                box.Box.HalfWidth)
        };
    }

    // A tug's boxes as its base link moves from tugPose to movedPose: itself,
    // built from its angle, its parts, and its towbar, if any, at the towbar
    // angle, so it stays on the gear that it holds.
    private IEnumerable<BoxPrimitive> MoveTug(
        Scene scene,
        BoxPrimitive box,
        TugDescription description,
        Pose2d tugPose,
        Pose2d movedPose,
        double towbarAngle)
    {
        yield return PlaceTug(box, description, movedPose);

        var towbarId = GetTowbarId(box.Id);
        foreach (var part in MoveSubtree(scene, box.Id, tugPose, movedPose))
            if (part.Id != box.Id && part.Id != towbarId)
                yield return part;

        if (description.Info.TowbarLength is { } towbarLength)
            yield return PlaceTowbar(
                box.Id, description.Info, movedPose, towbarAngle, towbarLength);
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
        // For a part, as of a collider, the vehicle whose mesh it is under.
        id = ScenePath.GetAncestorsAndSelf(id).FirstOrDefault(
            pathId => scene.TryGetBox(pathId, out var pathBox)
                && pathBox.Style is
                {
                    Model: not null,
                    Display: ModelDisplayMode.Mesh
                }) ?? id;
        foreach (var (box, description, tugPose, coupling) in FindTugs(scene))
        {
            if (box.Id != id && coupling?.AircraftId != id)
                continue;

            var info = description.Info;
            // From where it holds the towed gear, or would.
            var (x, y) = info.GetCouplingPoint(
                tugPose,
                coupling?.State.TowbarAngle ?? 0);
            var tugLength = 2 * box.Box.HalfLength;
            var length = DriveHandleToTugLengthRatio * tugLength
                + (info.TowbarLength ?? 0);
            var isAckermann = info.MotionModel == MotionModel.Ackermann;
            // A differential-drive tug rotates in place, any way, or while
            // coupled, as far as the articulation angle that it turns stays
            // within its limit.
            var (minAngle, maxAngle) = isAckermann
                ? (-info.MaxSteerAngle, info.MaxSteerAngle)
                : (-Math.PI, Math.PI);
            if (!isAckermann
                && coupling is
                {
                    Vehicle.AircraftInfo.MaxTowingAngle: var maxTowingAngle,
                    State: var coupledState
                })
            {
                var (articulationAngle, maxArticulationAngle)
                    = info.MaxTowbarAngle is { } maxTowbarAngle
                        ? (coupledState.TowbarAngle, maxTowbarAngle)
                        : (coupledState.TowingAngle, maxTowingAngle);
                articulationAngle = Pose2d.NormalizeAngle(articulationAngle);
                (minAngle, maxAngle) = (
                    Math.Clamp(
                        -maxArticulationAngle - articulationAngle, -Math.PI, 0),
                    Math.Clamp(
                        maxArticulationAngle - articulationAngle, 0, Math.PI));
            }
            drivenVehicle = (
                new(
                    new(x, y, tugPose.Theta),
                    length,
                    double.RadiansToDegrees(minAngle),
                    double.RadiansToDegrees(maxAngle),
                    !isAckermann),
                Move);
            return true;

            // By its motion model, with the aircraft coupled to it, if any:
            // along the arc that its steering sets, or rotating in place to
            // the angle, then straight.
            IEnumerable<BoxPrimitive> Move(double angle, double pull)
            {
                var (rotation, turn) = isAckermann
                    ? (0.0, pull * info.ComputeCurvature(angle))
                    : (angle, 0.0);
                if (coupling is not
                    {
                        AircraftId: var aircraftId,
                        Vehicle: var vehicle,
                        State: var state
                    })
                    return MoveTug(
                        scene,
                        box,
                        description,
                        tugPose,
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
                    .. MoveTug(
                        scene,
                        box,
                        description,
                        tugPose,
                        state.TugPose,
                        state.TowbarAngle),
                    .. MoveSubtree(
                        scene,
                        aircraftId,
                        aircraftPose,
                        vehicle.GetAircraftPose(state))
                ];
            }
        }

        if (scene.TryGetBox(id, out var aircraftBox)
            && TryGetVehicle(
                aircraftBox,
                _aircraftDescriptionsByUrl,
                out var aircraftDescription,
                out var aircraftPose))
        {
            var info = aircraftDescription.Info;
            var maxTowingAngle = double.RadiansToDegrees(info.MaxTowingAngle);
            var (x, y) = info.GetCouplingPoint(aircraftPose);
            drivenVehicle = (
                new(
                    new(x, y, aircraftPose.Theta),
                    AircraftDriveHandleLength,
                    -maxTowingAngle,
                    maxTowingAngle,
                    false),
                // As the towed gear leads, at a towing angle, as the chain
                // model's leading unit.
                (angle, pull) => MoveSubtree(
                    scene,
                    id,
                    aircraftPose,
                    aircraftPose.MoveAlongArc(
                        pull * Math.Cos(angle),
                        pull * Math.Sin(angle) / info.Wheelbase)));
            return true;
        }

        drivenVehicle = default;
        return false;
    }
}