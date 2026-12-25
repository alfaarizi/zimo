using Zimo.Core.Numerics;
using Zimo.Planning.Vehicles;

namespace Zimo.Planning.Tests.Vehicles;

public class VehicleDescriptionLoaderTests
{
    private const string AircraftYaml = """
        /**:
          ros__parameters:
            wheel_base: 10.0
            max_towing_angle: 1.5
        """;

    // Turned a quarter, as a model that faces +Y is in its base link.
    private const string Urdf = """
        <robot name="aircraft">
          <link name="base_link">
            <visual>
              <origin xyz="2 -3 1" rpy="0 0 1.5707963267948966"/>
              <geometry><mesh filename="model.glb"/></geometry>
            </visual>
          </link>
        </robot>
        """;

    [Fact]
    public void LoadTugDescription_Packages_HaveTheirDimensions()
    {
        Assert.Equal(
            new TugInfo(MotionModel.Ackermann, 0.584, 2.342, 0.9477),
            Playground.LoadTug("lektro_ap8800sda_ez").Info);
        Assert.Equal(
            new TugInfo(MotionModel.DifferentialDrive, 0),
            Playground.LoadTug("mototok_twin_7500_ng").Info);
        Assert.Equal(
            new TugInfo(MotionModel.Ackermann, 1.664, 1.143, 0.4739, 1.3963, 4.5),
            Playground.LoadTug("eagle_ett_12").Info);
    }

    [Theory]
    [InlineData("cessna_172", 1.651, 0.5236)]
    [InlineData("dassault_falcon_7x", 9.87, 1.7453)]
    [InlineData("pilatus_pc_24", 7.036, 1.0472)]
    [InlineData("piper_pa_23_250", 2.286, 0.2618)]
    public void LoadAircraftDescription_Package_HasItsDimensions(
        string aircraftName,
        double wheelbase,
        double maxTowingAngle)
        => Assert.Equal(
            new AircraftInfo(wheelbase, maxTowingAngle),
            Playground.LoadAircraft(aircraftName).Info);

    [Fact]
    public void LoadAircraftDescription_TurnedMesh_ReadsItsUrlAndOrigin()
    {
        var description = VehicleDescriptionLoader.LoadAircraftDescription(
            AircraftYaml, Urdf);

        Assert.Equal("model.glb", description.VisualMeshFilename);
        Assert.Equal(new Pose2d(2, -3, Math.PI / 2), description.VisualMeshOrigin);
    }

    [Fact]
    public void LoadAircraftDescription_OriginWithoutRotation_IsNotTurned()
    {
        var description = VehicleDescriptionLoader.LoadAircraftDescription(
            AircraftYaml,
            Urdf.Replace(" rpy=\"0 0 1.5707963267948966\"", ""));

        Assert.Equal(new Pose2d(2, -3, 0), description.VisualMeshOrigin);
    }

    [Fact]
    public void LoadAircraftDescription_WithoutMesh_Throws()
        => Assert.Throws<FormatException>(
            () => VehicleDescriptionLoader.LoadAircraftDescription(
                AircraftYaml, "<robot/>"));

    [Fact]
    public void LoadAircraftDescription_WithoutMaxTowingAngle_Throws()
        => Assert.Throws<KeyNotFoundException>(
            () => VehicleDescriptionLoader.LoadAircraftDescription(
                AircraftYaml.Replace("max_towing_angle", "max_angle"), Urdf));

    [Fact]
    public void GetVehiclePose_PosedModel_PutsTheModelBackAtItsOrigin()
    {
        var description = VehicleDescriptionLoader.LoadAircraftDescription(
            AircraftYaml, Urdf);
        var modelPose = new Pose2d(5, 7, 0.3);

        var vehiclePose = description.GetVehiclePose(modelPose);

        var actual = vehiclePose.TransformPose(description.VisualMeshOrigin);
        Assert.Equal(0.3 - Math.PI / 2, vehiclePose.Theta, 1e-12);
        Assert.Equal(modelPose.X, actual.X, 1e-12);
        Assert.Equal(modelPose.Y, actual.Y, 1e-12);
        Assert.Equal(modelPose.Theta, actual.Theta, 1e-12);
    }
}