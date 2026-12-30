using System.Runtime.InteropServices;
using Zimo.Core.Numerics;
using Zimo.Planning;
using Zimo.Planning.CollisionDetection;
using Zimo.Planning.Vehicles;
using Zimo.UI.Editing;
using Zimo.Visualization;
using Zimo.Visualization.Primitives;

namespace Zimo.UI.Planning;

/// <summary>
/// Keeps a planning scene as the editor's scene is, connects its tugs to the
/// aircraft they are near, and drives its vehicles by hand.
/// </summary>
/// <remarks>
/// Model URLs identify vehicles. Moving a tug beyond capture range releases it.
/// Based on MoveIt's PlanningSceneMonitor, Unreal sockets and Gazebo detachable
/// joints.
/// </remarks>
internal sealed class PlanningSceneMonitor
{
    private readonly PlanningScene _planningScene = new();

    // An object drawing one of these models is that vehicle, as its url names
    // the model's content.
    private readonly Dictionary<string, VehicleDescription<TugInfo>>
        _tugDescriptionsByUrl
        = LoadDescriptions(
            VehicleDescriptionLoader.LoadTugDescription,
            "lektro_ap8800sda_ez",
            "mototok_twin_7500_ng",
            "eagle_ett_12");
    private readonly Dictionary<string, VehicleDescription<AircraftInfo>>
        _aircraftDescriptionsByUrl
        = LoadDescriptions(
            VehicleDescriptionLoader.LoadAircraftDescription,
            "cessna_172",
            "dassault_falcon_7x",
            "pilatus_pc_24",
            "piper_pa_23_250");

    private readonly Dictionary<string, CompoundShape> _collidersByUrl
        = new(StringComparer.Ordinal);

    /// <summary>Incremented when a model's collider is set.</summary>
    public long Version { get; private set; }

    /// <summary>
    /// Gets the cell size, in meters, for the collider of the model at
    /// <paramref name="url"/>.
    /// </summary>
    public double GetColliderCellSize(string url)
    {
        // Also the tolerance. Three cells approximate half the CollisionBench
        // buffer.
        const double CellSize = 0.05;
        // Finer, as a towbar turns close to the tug and the aircraft.
        const double TowbarCellSize = 0.01;

        return IsTowbar(url) ? TowbarCellSize : CellSize;
    }

    /// <summary>
    /// Tests whether the model at <paramref name="url"/> is an obstacle, as one
    /// that no description names.
    /// </summary>
    public bool IsObstacle(string url)
        => !_tugDescriptionsByUrl.ContainsKey(url)
            && !_aircraftDescriptionsByUrl.ContainsKey(url)
            && !IsTowbar(url);

    /// <summary>
    /// Sets the collider of the model at <paramref name="url"/>, in the model's
    /// frame, and gets it with a tug's hitch split from its chassis.
    /// </summary>
    public CompoundShape SetCollider(string url, CompoundShape collider)
    {
        if (_tugDescriptionsByUrl.TryGetValue(url, out var tugDescription))
        {
            tugDescription = tugDescription with { CollisionShape = collider };
            _tugDescriptionsByUrl[url] = tugDescription;
            collider = tugDescription.CollisionShape;
        }
        if (_aircraftDescriptionsByUrl.TryGetValue(
            url, out var aircraftDescription))
            _aircraftDescriptionsByUrl[url]
                = aircraftDescription with { CollisionShape = collider };
        foreach (var (tugUrl, description) in _tugDescriptionsByUrl.ToArray())
            if (description.Towbar is { } towbar
                && towbar.VisualMeshFilename == url)
                _tugDescriptionsByUrl[tugUrl] = description with
                {
                    Towbar = towbar with { CollisionShape = collider }
                };
        _collidersByUrl[url] = collider;
        Version++;
        return collider;
    }

    /// <summary>
    /// Moves each tug, with its parts, onto a towed gear near it that no other
    /// tug holds, sets each tug's towbar, if any, as a child part, and replaces
    /// the planning scene with what <paramref name="scene"/> then holds. A scene
    /// rule.
    /// </summary>
    public void Update(Scene scene)
    {
        // Rounding, in meters and radians, so reconnecting a connected tug
        // changes nothing.
        const double LinearSlop = 1e-9;
        const double AngularSlop = 1e-9;

        List<Tug> tugs = [];
        List<Aircraft> aircraft = [];
        List<Point2d> towedGears = [];
        HashSet<string> vehicleColliderIds = new(StringComparer.Ordinal);
        foreach (var box in scene.Boxes)
        {
            if (box.Style is not
                {
                    Model: { OriginalString: var url },
                    Display: ModelDisplayMode.Mesh
                })
                continue;

            var colliderId = GetColliderId(box.Id);
            var modelPose = box.GetModelPose();
            if (_tugDescriptionsByUrl.TryGetValue(url, out var tugDescription))
            {
                var tug = new Tug(
                    box.Id,
                    WithColliderAt(colliderId, tugDescription),
                    tugDescription.GetVehiclePose(modelPose));
                if (tug is
                    {
                        TowbarId: { } towbarId,
                        Description: { Towbar: { } towbar } description
                    })
                {
                    var towbarColliderId = GetColliderId(towbarId);
                    vehicleColliderIds.Add(towbarColliderId);
                    if (!HasCollider(towbarColliderId))
                        tug = tug with
                        {
                            Description = description with
                            {
                                Towbar = towbar with { CollisionShape = null }
                            }
                        };
                }
                tugs.Add(tug);
            }
            else if (_aircraftDescriptionsByUrl.TryGetValue(
                url, out var aircraftDescription))
            {
                var pose = aircraftDescription.GetVehiclePose(modelPose);
                aircraft.Add(new(
                    box.Id,
                    WithColliderAt(colliderId, aircraftDescription),
                    pose));
                towedGears.Add(aircraftDescription.Info.GetCouplingPoint(pose));
            }
            else
                continue;
            vehicleColliderIds.Add(colliderId);
        }

        List<BoxPrimitive> boxes = [];
        var connectedTugs = ConnectTugs();
        for (var tugIndex = 0; tugIndex < tugs.Count; tugIndex++)
        {
            var (tug, connectedTug) = (tugs[tugIndex], connectedTugs[tugIndex]);
            // Unless only rounding would move it.
            if (!IsNear(connectedTug.Pose, tug.Pose))
                boxes.AddRange(MoveTug(
                    scene, tug, connectedTug.Pose, connectedTug.TowbarAngle));
            else if (CreateTowbar(
                    tug, connectedTug.Pose, connectedTug.TowbarAngle)
                    is { } towbar
                && !IsDrawn(towbar))
                boxes.AddRange(PlaceWithParts(towbar, scene.Boxes));
        }
        scene.SetBoxes(CollectionsMarshal.AsSpan(boxes));

        List<CollisionObject> collisionObjects = [];
        foreach (var box in scene.Boxes)
            if (IsCollider(box)
                && !vehicleColliderIds.Contains(box.Id)
                && _collidersByUrl.TryGetValue(
                    box.Style.Model!.OriginalString, out var collider))
                collisionObjects.Add(new(box.Id, collider, box.GetModelPose()));
        _planningScene.Update(collisionObjects, connectedTugs, aircraft);

        // Only prisms collide, since only they have heights, and a model on a
        // flat box is not drawn.
        static bool IsCollider(BoxPrimitive box)
            => box is
            {
                Style: { Model: not null, Display: ModelDisplayMode.Prisms },
                Box: { HalfLength: > 0, HalfWidth: > 0 }
            };

        VehicleDescription<TInfo> WithColliderAt<TInfo>(
            string colliderId,
            VehicleDescription<TInfo> description)
            => HasCollider(colliderId)
                ? description
                : description with { CollisionShape = null };

        bool HasCollider(string colliderId)
            => scene.TryGetBox(colliderId, out var collider)
                && IsCollider(collider);

        // Each to a towed gear that its hitch, or its towbar's far end, is near,
        // the nearest pairs first, as each gear takes one tug. That end lies
        // where its part does, or straight behind, as it trails while
        // unconnected.
        Tug[] ConnectTugs()
        {
            // How near a towed gear a coupling point snaps onto it, in meters.
            const double CaptureDistance = 0.5;

            List<(double Distance, int TugIndex, int AircraftIndex)> pairs = [];
            for (var tugIndex = 0; tugIndex < tugs.Count; tugIndex++)
            {
                var tug = tugs[tugIndex];
                var info = tug.Description.Info;
                var straightCouplingPoint = info.GetCouplingPoint(tug.Pose, 0);
                var couplingPoint
                    = tug.TowbarId is { } towbarId
                        && scene.TryGetBox(towbarId, out var towbar)
                        ? info.GetCouplingPoint(
                            tug.Pose,
                            tug.Pose.Theta - towbar.Box.Pose.Theta)
                        : straightCouplingPoint;
                for (
                    var aircraftIndex = 0;
                    aircraftIndex < aircraft.Count;
                    aircraftIndex++)
                {
                    var towedGear = towedGears[aircraftIndex];
                    var distance = Math.Min(
                        Point2d.Distance(couplingPoint, towedGear),
                        Point2d.Distance(straightCouplingPoint, towedGear));
                    if (distance > CaptureDistance)
                        continue;

                    // A tug keeps its aircraft while either is dragged, unless
                    // another tug is right on the gear, as after an undo.
                    if (_planningScene.TugsById.GetValueOrDefault(tug.Id)
                        ?.TowedAircraftId == aircraft[aircraftIndex].Id)
                        distance = Math.Min(distance, LinearSlop);
                    pairs.Add((distance, tugIndex, aircraftIndex));
                }
            }
            pairs.Sort();

            Tug[] connectedTugs = [.. tugs];
            HashSet<string> towedAircraftIds = new(StringComparer.Ordinal);
            // Through a span, as a list's enumerator is slow in WebAssembly.
            foreach (var (_, tugIndex, aircraftIndex)
                in CollectionsMarshal.AsSpan(pairs))
            {
                var (tug, towedAircraft)
                    = (connectedTugs[tugIndex], aircraft[aircraftIndex]);
                if (tug.TowedAircraftId is not null
                    || !towedAircraftIds.Add(towedAircraft.Id))
                    continue;

                var state = new ArticulatedVehicle(
                        tug.Description.Info, towedAircraft.Description.Info)
                    .Connect(tug.Pose, towedAircraft.Pose);
                connectedTugs[tugIndex] = tug with
                {
                    Pose = state.TugPose,
                    TowbarAngle = state.TowbarAngle,
                    TowedAircraftId = towedAircraft.Id
                };
            }
            return connectedTugs;
        }

        bool IsDrawn(BoxPrimitive candidate)
            => scene.TryGetBox(candidate.Id, out var current)
                && current == candidate with
                {
                    Box = new(
                        current.Box.Pose,
                        candidate.Box.HalfLength,
                        candidate.Box.HalfWidth)
                }
                && IsNear(current.Box.Pose, candidate.Box.Pose);

        static bool IsNear(Pose2d pose, Pose2d otherPose)
            => Math.Abs(pose.X - otherPose.X) <= LinearSlop
                && Math.Abs(pose.Y - otherPose.Y) <= LinearSlop
                && Math.Abs(pose.Theta - otherPose.Theta) <= AngularSlop;
    }

    /// <summary>
    /// Finds, by the id of each object that draws prisms, the indices of those
    /// that intersect another object's.
    /// </summary>
    public IReadOnlyDictionary<string, int[]> CheckCollision()
        => _planningScene.CheckCollision().CollidingPrismIndicesById.ToDictionary(
            collision => _planningScene.CollisionObjectsById.ContainsKey(
                collision.Key)
                    ? collision.Key
                    : GetColliderId(collision.Key),
            collision => collision.Value);

    /// <summary>Finds the ids of the towbars past their max angles.</summary>
    public string[] CheckTowbarLimits()
    {
        List<string> ids = [];
        foreach (var tug in _planningScene.TugsById.Values)
            if (!tug.Description.Info.IsTowbarAngleWithinLimits(tug.TowbarAngle)
                && tug.TowbarId is { } towbarId)
                ids.Add(towbarId);
        return [.. ids];
    }

    /// <summary>
    /// Gets the drive handle of the vehicle at <paramref name="vehicleId"/> or
    /// that it is part of, if any. For an aircraft, this is the tug connected to
    /// it, if any.
    /// </summary>
    public DriveHandle? GetDriveHandle(string? vehicleId)
    {
        if (!TryFindDrivenVehicle(vehicleId, out var tug, out var aircraft))
            return null;

        if (tug is null)
        {
            var aircraftInfo = aircraft!.Description.Info;
            return new(
                aircraft.Pose.TransformPose(new(aircraftInfo.Wheelbase, 0, 0)),
                -aircraftInfo.MaxTowingAngle,
                aircraftInfo.MaxTowingAngle,
                false);
        }

        var info = tug.Description.Info;
        var isAckermann = info.MotionModel == MotionModel.Ackermann;
        // A differential-drive tug rotates in place, any way, or while
        // connected, as far as the articulation angle that it turns stays
        // within its limit.
        var (minAngle, maxAngle) = isAckermann
            ? (-info.MaxSteerAngle, info.MaxSteerAngle)
            : (-Math.PI, Math.PI);
        if (!isAckermann && aircraft is not null)
        {
            var (articulationAngle, maxArticulationAngle)
                = info.MaxTowbarAngle is { } maxTowbarAngle
                    ? (Pose2d.NormalizeAngle(tug.TowbarAngle), maxTowbarAngle)
                    : (
                        tug.ComputeTowingAngle(aircraft),
                        aircraft.Description.Info.MaxTowingAngle);
            (minAngle, maxAngle) = (
                Math.Clamp(
                    -maxArticulationAngle - articulationAngle, -Math.PI, 0),
                Math.Clamp(
                    maxArticulationAngle - articulationAngle, 0, Math.PI));
        }
        return new(
            // The base link of a differential-drive tug, as it has no wheelbase.
            tug.Pose.TransformPose(new(info.Wheelbase, 0, 0)),
            minAngle,
            maxAngle,
            !isAckermann);
    }

    /// <summary>
    /// Drives the vehicle at <paramref name="vehicleId"/>, as
    /// <see cref="GetDriveHandle"/> finds it, by pulling its drive handle, as a
    /// step of a drag.
    /// </summary>
    /// <param name="scene">The scene that holds the vehicle.</param>
    /// <param name="vehicleId">The id of the vehicle or of a part of it.</param>
    /// <param name="handleAngle">
    /// The handle's angle from straight ahead, in radians, within its range.
    /// </param>
    /// <param name="handleTravel">
    /// How far the handle is pulled, in meters, negative to push.
    /// </param>
    /// <remarks>
    /// Follows the vehicle's motion model. The steered axle of an Ackermann tug,
    /// or the towed gear of an aircraft alone, rolls along the handle. A
    /// differential-drive tug rotates in place, then rolls straight. A connected
    /// tug holds an articulation angle at its limit, steering as little as needed
    /// within its own, as a driver would, and from past one, where the gizmo
    /// can leave it, moves no further past.
    /// </remarks>
    public void Drive(
        Scene scene,
        string vehicleId,
        double handleAngle,
        double handleTravel)
    {
        // The longest travel, in meters, and turn, in radians, integrated at
        // once, named after Nav2's trajectory generator. The turn's square is
        // within LimitYawRate's margin, so a tug pushed along a limit never sticks.
        const double LinearGranularity = 0.1;
        const double AngularGranularity = 0.01;

        if (!TryFindDrivenVehicle(vehicleId, out var tug, out var aircraft))
            return;

        var wheelbase = tug?.Description.Info.Wheelbase
            ?? aircraft!.Description.Info.Wheelbase;
        // In place to the angle, then straight, or along the arc that the steered
        // axle sets as it rolls along the handle.
        var (rotation, travel, turn)
            = tug?.Description.Info.MotionModel == MotionModel.DifferentialDrive
                ? (handleAngle, handleTravel, 0.0)
                : (
                    0.0,
                    handleTravel * Math.Cos(handleAngle),
                    handleTravel * Math.Sin(handleAngle) / wheelbase);
        if (tug is null)
        {
            var movedPose = aircraft!.Pose.MoveAlongArc(travel, turn);
            scene.SetBoxes(
                [.. MoveSubtree(scene, aircraft.Id, aircraft.Pose, movedPose)]);
            return;
        }

        if (aircraft is null)
        {
            var movedPose = tug.Pose
                .MoveAlongArc(0, rotation)
                .MoveAlongArc(travel, turn);
            scene.SetBoxes([.. MoveTug(scene, tug, movedPose, 0)]);
            return;
        }

        var vehicle = new ArticulatedVehicle(
            tug.Description.Info, aircraft.Description.Info);
        var state = new ArticulatedVehicleState(
            tug.Pose, tug.ComputeTowingAngle(aircraft), tug.TowbarAngle);
        // From the state too, so it turns no full turn from the pose after.
        var aircraftPose = vehicle.GetAircraftPose(state);
        if (rotation != 0)
            PropagateWithinLimits(0, rotation);
        if (travel != 0)
            PropagateWithinLimits(travel, turn);
        scene.SetBoxes(
        [
            .. MoveTug(scene, tug, state.TugPose, state.TowbarAngle),
            .. MoveSubtree(
                scene,
                aircraft.Id,
                aircraftPose,
                vehicle.GetAircraftPose(state))
        ]);

        // Advances the state along an arc, in steps that each turn as near the
        // turn as the vehicle's limits allow, up to where none does.
        void PropagateWithinLimits(double arcTravel, double arcTurn)
        {
            var stepCount = (int)Math.Ceiling(Math.Max(
                Math.Abs(arcTravel) / LinearGranularity,
                Math.Abs(arcTurn) / AngularGranularity));
            var duration = 1.0 / stepCount;
            var isWithinLimits = vehicle.AreArticulationAnglesWithinLimits(state);
            for (var stepIndex = 0; stepIndex < stepCount; stepIndex++)
            {
                if (vehicle.LimitYawRate(state, duration, arcTravel, arcTurn)
                    is not { } yawRate)
                    break;

                var nextState = vehicle.Propagate(
                    state, duration, arcTravel, yawRate, yawRate, yawRate);
                var isNextWithinLimits
                    = vehicle.AreArticulationAnglesWithinLimits(nextState);
                if (isWithinLimits && !isNextWithinLimits)
                    break;
                (state, isWithinLimits) = (nextState, isNextWithinLimits);
            }
        }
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
                typeof(PlanningSceneMonitor).Assembly
                    .GetManifestResourceStream(name)!);
            return reader.ReadToEnd();
        }
    }

    private static string GetColliderId(string vehicleId)
        => $"{vehicleId}/{SceneExtensions.PrismsPath}";

    // A tug's towbar part, if any, from its hitch at the towbar angle.
    private static BoxPrimitive? CreateTowbar(
        Tug tug,
        Pose2d tugPose,
        double towbarAngle)
    {
        // Across the wheels, in meters.
        const double TowbarWidth = 0.578;

        var (info, towbar) = (tug.Description.Info, tug.Description.Towbar);
        if (towbar is null
            || tug.TowbarId is not { } towbarId
            || info.TowbarLength is not { } towbarLength)
            return null;

        return new(
            towbarId,
            new(
                info.GetTowbarPose(tugPose, towbarAngle)
                    .TransformPose(new(-towbarLength / 2, 0, 0)),
                towbarLength / 2,
                TowbarWidth / 2),
            Scene.DefaultStyle with
            {
                Model = new(towbar.VisualMeshFilename, UriKind.Relative),
                ModelBoundsCenter = new(-towbarLength / 2, 0)
            });
    }

    // An object, with its collider, found among boxes, moved to where it is.
    private static List<BoxPrimitive> PlaceWithParts(
        BoxPrimitive placedBox,
        IReadOnlyList<BoxPrimitive> boxes)
    {
        var partIdPrefix = $"{placedBox.Id}/";
        List<BoxPrimitive> placedBoxes = [placedBox];
        foreach (var box in boxes)
            if (box.Id.StartsWith(partIdPrefix, StringComparison.Ordinal))
                placedBoxes.Add(box with { Box = placedBox.Box });
        return placedBoxes;
    }

    // The object at id, with its parts, moved rigidly as a pose moves from
    // before to after.
    private static List<BoxPrimitive> MoveSubtree(
        Scene scene,
        string id,
        Pose2d before,
        Pose2d after)
    {
        var partIdPrefix = $"{id}/";
        List<BoxPrimitive> movedBoxes = [];
        foreach (var box in scene.Boxes)
            if (box.Id == id
                || box.Id.StartsWith(partIdPrefix, StringComparison.Ordinal))
                movedBoxes.Add(box with
                {
                    Box = new(
                        box.Box.Pose.MoveWith(before, after),
                        box.Box.HalfLength,
                        box.Box.HalfWidth)
                });
        return movedBoxes;
    }

    // A tug's boxes as its base link moves to a pose. Its own is built from its
    // angle, as storage reads it back, and its towbar, if any, from the towbar
    // angle, so it stays on the gear that it holds.
    private static List<BoxPrimitive> MoveTug(
        Scene scene,
        Tug tug,
        Pose2d movedPose,
        double towbarAngle)
    {
        var movedBoxes = MoveSubtree(scene, tug.Id, tug.Pose, movedPose);
        var box = scene[tug.Id];
        var modelPose = movedPose.TransformPose(tug.Description.VisualMeshOrigin);
        var (x, y) = modelPose.TransformPoint(box.Style.ModelBoundsCenter);
        // Set after, and so over, those moved rigidly.
        movedBoxes.Add(box with
        {
            Box = new(
                new(x, y, modelPose.Theta),
                box.Box.HalfLength,
                box.Box.HalfWidth)
        });
        if (CreateTowbar(tug, movedPose, towbarAngle) is { } towbar)
            movedBoxes.AddRange(PlaceWithParts(towbar, movedBoxes));
        return movedBoxes;
    }

    private bool IsTowbar(string url)
        => _tugDescriptionsByUrl.Values.Any(
            description => description.Towbar?.VisualMeshFilename == url);

    // The vehicle at an id or that it is part of, as a tug, with the aircraft
    // connected to it, if any, or else as an aircraft alone.
    private bool TryFindDrivenVehicle(
        string? id,
        out Tug? tug,
        out Aircraft? aircraft)
    {
        (tug, aircraft) = (null, null);
        var (tugsById, aircraftById)
            = (_planningScene.TugsById, _planningScene.AircraftById);
        var vehicleId = id is null
            ? null
            : ScenePath.GetAncestorsAndSelf(id).FirstOrDefault(
                pathId => tugsById.ContainsKey(pathId)
                    || aircraftById.ContainsKey(pathId));
        if (vehicleId is null)
            return false;

        tug = tugsById.GetValueOrDefault(vehicleId)
            ?? tugsById.Values.FirstOrDefault(
                candidate => candidate.TowedAircraftId == vehicleId);
        aircraft = aircraftById.GetValueOrDefault(
            tug?.TowedAircraftId ?? vehicleId);
        return true;
    }
}