using System.Xml.Linq;
using Zimo.Core.Geometry;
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
          <link name="towed_gear">
            <collision>
              <origin xyz="0 0 0.5"/>
              <geometry><cylinder radius="0.6" length="1.2"/></geometry>
            </collision>
          </link>
          <joint name="towed_gear_joint" type="fixed">
            <origin xyz="10 0.1 0.2"/>
          </joint>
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
            new TugInfo(MotionModel.Ackermann, 1.62, 1.143, 0.4739, 1.0472, 4.5),
            Playground.LoadTug("eagle_ett_12").Info);
    }

    [Theory]
    [InlineData("lektro_ap8800sda_ez", 0.8, 0.65)]
    [InlineData("mototok_twin_7500_ng", 0.65, 0.4)]
    [InlineData("eagle_ett_12", 0.2, 0.75)]
    public void LoadTugDescription_Package_HasItsHitch(
        string tugName,
        double radius,
        double maxZ)
    {
        var description = Playground.LoadTug(tugName);

        var hitch = description.Hitch!.Value;
        Assert.Equal(
            description.Info.GetHitch(default), hitch.Footprint.Center);
        Assert.Equal(radius, hitch.Footprint.Radius);
        // Under the lowest prisms, which reach a voxel's half below the floor.
        Assert.Equal(-0.05, hitch.MinZ, 1e-12);
        Assert.Equal(maxZ, hitch.MaxZ, 1e-12);
    }

    [Fact]
    public void LoadTugDescription_PackageWithATowbar_ReachesTheTowedGear()
    {
        var description = Playground.LoadTug("eagle_ett_12");

        var towbar = description.Towbar!;
        var prisms = towbar.Shape.Prisms;
        // Its eye on the hitch pin, and its head on the towed gear's axle.
        Assert.Equal([0, 1, 6], towbar.CollisionGroupPrismIndices!.Order());
        Assert.True(Contains(prisms[0], 0));
        Assert.True(Contains(prisms[6], -description.Info.TowbarLength!.Value));
        // Its wheels off the ground, as ISO 9667 asks of a bar while towing.
        Assert.Equal(0.05, prisms.Min(prism => prism.MinZ), 1e-12);
        // Without gaps, so that nothing passes through it.
        Assert.All(
            Enumerable.Range(0, 46),
            index => Assert.Contains(
                prisms, prism => Contains(prism, -index / 10.0)));

        static bool Contains(ConvexPrism3d prism, double x)
            => prism.Footprint.Vertices.Min(vertex => vertex.X) <= x
                && prism.Footprint.Vertices.Max(vertex => vertex.X) >= x;
    }

    [Fact]
    public void LoadTugDescription_PackageWithATowbar_HasItsJointsLimit()
    {
        var maxTowbarAngle
            = Playground.LoadTug("eagle_ett_12").Info.MaxTowbarAngle!.Value;

        var limit = XDocument.Parse(Playground.ReadUrdf("eagle_ett_12"))
            .Descendants("limit")
            .Single();
        Assert.Equal(-maxTowbarAngle, (double)limit.Attribute("lower")!);
        Assert.Equal(maxTowbarAngle, (double)limit.Attribute("upper")!);
    }

    [Theory]
    [InlineData("lektro_ap8800sda_ez")]
    [InlineData("mototok_twin_7500_ng")]
    public void LoadTugDescription_TowbarlessPackage_HasNoTowbar(string tugName)
        => Assert.Null(Playground.LoadTug(tugName).Towbar);

    [Fact]
    public void LoadTugDescription_LinkAfterTheTowbar_IsNotPartOfIt()
    {
        const string Collision = """
            <collision>
              <origin xyz="0 0 0.5"/>
              <geometry><box size="1 1 1"/></geometry>
            </collision>
            """;
        var urdf = Urdf.Replace(
            "</robot>",
            $"""
            <link name="towbar">{Collision}</link>
            <link name="beacon">{Collision}</link>
            </robot>
            """);

        var description = VehicleDescriptionLoader.LoadTugDescription(
            "motion_model: DifferentialDrive\nhitch_offset: 0", urdf);

        Assert.Single(description.Towbar!.Shape.Prisms);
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

    [Theory]
    [InlineData("cessna_172", 0.6, 0.7)]
    [InlineData("dassault_falcon_7x", 0.6, 1.1)]
    [InlineData("pilatus_pc_24", 0.6, 1.35)]
    [InlineData("piper_pa_23_250", 0.35, 0.8)]
    public void LoadAircraftDescription_Package_HasItsTowedGear(
        string aircraftName,
        double radius,
        double maxZ)
    {
        var description = Playground.LoadAircraft(aircraftName);

        var towedGear = description.TowedGear!.Value;
        Assert.Equal(
            description.Info.GetCouplingPoint(default), towedGear.Footprint.Center);
        Assert.Equal(radius, towedGear.Footprint.Radius);
        // Under the lowest prisms, which reach a voxel's half below the floor.
        Assert.Equal(-0.05, towedGear.MinZ, 1e-12);
        Assert.Equal(maxZ, towedGear.MaxZ, 1e-12);
    }

    [Fact]
    public void LoadAircraftDescription_TowedGearLink_IsPlacedByItsJoint()
    {
        var towedGear = VehicleDescriptionLoader
            .LoadAircraftDescription(AircraftYaml, Urdf)
            .TowedGear!.Value;

        Assert.Equal(new(new(10, 0.1), 0.6), towedGear.Footprint);
        Assert.Equal(0.1, towedGear.MinZ, 1e-12);
        Assert.Equal(1.3, towedGear.MaxZ, 1e-12);
    }

    [Fact]
    public void LoadAircraftDescription_WithoutTowedGear_Throws()
        => Assert.Throws<FormatException>(
            () => VehicleDescriptionLoader.LoadAircraftDescription(
                AircraftYaml, Urdf.Replace("cylinder", "box")));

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