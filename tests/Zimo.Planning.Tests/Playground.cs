using Zimo.Planning.Vehicles;

namespace Zimo.Planning.Tests;

/// <summary>
/// Loads the reference tugs and aircraft of <c>vehicles/</c>, by the names of
/// their packages.
/// </summary>
internal static class Playground
{
    /// <summary>Creates a tug towing the Falcon 7X.</summary>
    public static ArticulatedVehicle CreateArticulatedVehicle(string tugName)
        => new(LoadTug(tugName).Info, LoadAircraft("dassault_falcon_7x").Info);

    public static VehicleDescription<TugInfo> LoadTug(string name)
        => Load(name, VehicleDescriptionLoader.LoadTugDescription);

    public static VehicleDescription<AircraftInfo> LoadAircraft(string name)
        => Load(name, VehicleDescriptionLoader.LoadAircraftDescription);

    private static VehicleDescription<TInfo> Load<TInfo>(
        string name,
        Func<string, string, VehicleDescription<TInfo>> load)
    {
        var folder = Path.Combine(
            AppContext.BaseDirectory, "vehicles", $"{name}_description");
        return load(
            File.ReadAllText(Path.Combine(folder, "vehicle_info.param.yaml")),
            File.ReadAllText(Path.Combine(folder, "vehicle.urdf")));
    }
}