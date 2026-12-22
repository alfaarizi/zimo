using System.Runtime.InteropServices;
using Zimo.Assets;
using Zimo.Core.Numerics;
using Zimo.Planning.Vehicles;
using Zimo.Visualization;
using Zimo.Visualization.Primitives;

namespace Zimo.UI.Towing;

using Coupling = (
    TugPreset Preset,
    BoxPrimitive LandingGearPart,
    Pose2d ModelPose,
    Pose2d TugPose);
using ModelLandingGear = (LandingGear LandingGear, Point2d Center);

/// <summary>
/// The landing gear of each model, by url, and the tug that each landing gear
/// part couples, posed from the aircraft's pose and the hitch angles.
/// </summary>
/// <remarks>
/// The aircraft's pose and the hitch angles are the state, and the tug's pose
/// follows from them by forward kinematics, as MoveIt derives link poses from
/// joint values.
/// </remarks>
public sealed class TowingModel
{
    // The widest towing angle, for landing gear whose max is not set, as
    // posing does not check limits.
    private const double UnsetMaxTowingAngle = 180;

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
    /// Sizes each tug's box and sets its model by its preset, and poses it at
    /// the landing gear part that couples it once that model's landing gear is
    /// set. A scene rule.
    /// </summary>
    public void PoseTugs(Scene scene)
    {
        List<BoxPrimitive> tugs = [];
        foreach (var tug in scene.Boxes)
        {
            if (tug.Tug is not { } presetId
                || !VehicleLibrary.Presets.TryGetValue(presetId, out var preset))
                continue;

            var model = preset.Model;
            var pose = tug.Box.Pose;
            if (TryCouple(scene, tug, out var coupling))
            {
                var tugPose = coupling.ModelPose.TransformPose(coupling.TugPose);
                var (x, y) = tugPose.TransformPoint(model.Center);
                // From its angle, as storage reads it back, so a reload
                // changes nothing.
                pose = new(x, y, tugPose.Theta);
            }
            tugs.Add(tug with
            {
                Box = new(pose, model.Length / 2, model.Width / 2),
                Style = tug.Style with { Model = model.Url }
            });
        }
        scene.SetBoxes(CollectionsMarshal.AsSpan(tugs));
    }

    /// <summary>
    /// Finds, by the id of each landing gear part that couples a tug, what its
    /// wedge draws of that tug.
    /// </summary>
    public Dictionary<string, TowingShapes> FindTowingShapes(Scene scene)
    {
        Dictionary<string, TowingShapes> shapesById = new(StringComparer.Ordinal);
        foreach (var tug in scene.Boxes)
        {
            if (!TryCouple(scene, tug, out var coupling))
                continue;

            var (preset, landingGearPart, _, tugPose) = coupling;
            shapesById[landingGearPart.Id] = new(
                tug.TowingAngle,
                Math.Abs(tug.TowingAngle) > landingGearPart.MaxTowingAngle,
                preset.TowbarLength is null
                    ? null
                    : tugPose.TransformPoint(new(-preset.Tug.HitchOffset, 0)),
                Math.Abs(tug.TowbarAngle) > preset.Tug.MaxTowbarAngle);
        }
        return shapesById;
    }

    // Couples a tug at its parent, a landing gear part, once its preset and
    // that model's landing gear are known: the tug's pose in the model's
    // frame, and that frame's pose.
    private bool TryCouple(Scene scene, BoxPrimitive tug, out Coupling coupling)
    {
        coupling = default;
        if (tug.Tug is not { } presetId
            || !VehicleLibrary.Presets.TryGetValue(presetId, out var preset)
            || ScenePath.GetParent(tug.Id) is not { } landingGearId
            || !scene.TryGetBox(landingGearId, out var landingGearPart)
            || landingGearPart.Style is not
            {
                Model: { } url,
                Display: ModelDisplayMode.LandingGear
            }
            || !_models.TryGetValue(url.OriginalString, out var model))
            return false;

        var (landingGear, center) = model;
        var vehicle = new ArticulatedVehicle(
            preset.Tug,
            landingGear,
            landingGearPart.MaxTowingAngle ?? UnsetMaxTowingAngle,
            preset.TowbarLength);
        coupling = (
            preset,
            landingGearPart,
            // The model's center sits on the box's.
            landingGearPart.Box.Pose.TransformPose(new(-center.X, -center.Y, 0)),
            vehicle.CreateState(
                landingGear.Pose,
                double.DegreesToRadians(tug.TowingAngle),
                double.DegreesToRadians(tug.TowbarAngle)).TugPose);
        return true;
    }
}