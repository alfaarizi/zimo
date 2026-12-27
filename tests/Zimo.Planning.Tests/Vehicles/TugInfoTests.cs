using Zimo.Core.Numerics;
using Zimo.Planning.Vehicles;

namespace Zimo.Planning.Tests.Vehicles;

public class TugInfoTests
{
    [Fact]
    public void MaxCurvature_FrontSteerTug_MatchesAckermannWheelAngles()
    {
        // The LEKTRO 88i steer wheels turn 70 and 43 degrees, so the rear
        // axle turns about a point the wheelbase times their mean cotangent
        // away.
        var tugInfo = Playground.LoadTug("lektro_ap8800sda_ez").Info;
        var meanCotangent = (1 / Math.Tan(double.DegreesToRadians(70))
            + 1 / Math.Tan(double.DegreesToRadians(43))) / 2;

        Assert.Equal(
            tugInfo.Wheelbase * meanCotangent,
            1 / tugInfo.MaxCurvature,
            0.005);
    }

    [Fact]
    public void MaxCurvature_DifferentialDriveTug_IsInfinite()
    {
        var tugInfo = Playground.LoadTug("mototok_twin_7500_ng").Info;

        Assert.Equal(double.PositiveInfinity, tugInfo.MaxCurvature);
    }

    [Theory]
    [InlineData(0, 0)]
    [InlineData(Math.PI / 4, 0.5)]
    [InlineData(-Math.PI / 4, -0.5)]
    public void ComputeCurvature_SteerAngle_IsItsTanOverTheWheelbase(
        double steerAngle,
        double expected)
    {
        var tugInfo = new TugInfo(
            MotionModel.Ackermann,
            hitchOffset: 0,
            wheelbase: 2,
            maxSteerAngle: 1);

        Assert.Equal(expected, tugInfo.ComputeCurvature(steerAngle), 1e-12);
    }

    [Theory]
    [InlineData(1, true)]
    [InlineData(-1, true)]
    [InlineData(1.01, false)]
    [InlineData(-1.01, false)]
    [InlineData(Math.Tau + 0.5, true)]
    public void IsTowbarAngleWithinLimits_TowbarTug_ComparesTheNormalizedAngle(
        double towbarAngle,
        bool expected)
        => Assert.Equal(
            expected,
            CreateTowbarTug().IsTowbarAngleWithinLimits(towbarAngle));

    [Fact]
    public void IsTowbarAngleWithinLimits_TowbarlessTug_IsTrue()
        => Assert.True(new TugInfo(MotionModel.DifferentialDrive, hitchOffset: 1)
            .IsTowbarAngleWithinLimits(3));

    // Facing +Y at (10, 20), so its hitch, 2 m behind, is at (10, 18). A towbar
    // turned a quarter from it heads along +X, so its far end is 4 m toward -X.
    [Fact]
    public void GetCouplingPoint_TurnedTowbar_IsItsFarEnd()
    {
        var tugInfo = CreateTowbarTug();
        var tugPose = new Pose2d(10, 20, Math.PI / 2);

        var hitch = tugInfo.GetHitch(tugPose);
        var couplingPoint = tugInfo.GetCouplingPoint(tugPose, Math.PI / 2);
        var towbarPose = tugInfo.GetTowbarPose(tugPose, Math.PI / 2);

        Assert.Equal(10, hitch.X, 1e-12);
        Assert.Equal(18, hitch.Y, 1e-12);
        Assert.Equal(6, couplingPoint.X, 1e-12);
        Assert.Equal(18, couplingPoint.Y, 1e-12);
        Assert.Equal(10, towbarPose.X, 1e-12);
        Assert.Equal(18, towbarPose.Y, 1e-12);
        Assert.Equal(0, towbarPose.Theta, 1e-12);
    }

    [Fact]
    public void GetCouplingPoint_TowbarlessTug_IsTheHitch()
    {
        var tugInfo = new TugInfo(MotionModel.DifferentialDrive, hitchOffset: 2);
        var tugPose = new Pose2d(3, -4, 0.7);

        Assert.Equal(
            tugInfo.GetHitch(tugPose),
            tugInfo.GetCouplingPoint(tugPose, 0));
    }

    [Fact]
    public void Constructor_NaNHitchOffset_Throws()
        => Assert.Throws<ArgumentOutOfRangeException>(() => new TugInfo(
            MotionModel.DifferentialDrive,
            hitchOffset: double.NaN));

    [Fact]
    public void Constructor_AckermannWithoutWheelbase_Throws()
        => Assert.Throws<ArgumentOutOfRangeException>(() => new TugInfo(
            MotionModel.Ackermann,
            hitchOffset: 0,
            maxSteerAngle: Math.PI / 4));

    [Fact]
    public void Constructor_SteerAngleOfAQuarterTurn_Throws()
        => Assert.Throws<ArgumentOutOfRangeException>(() => new TugInfo(
            MotionModel.Ackermann,
            hitchOffset: 0,
            wheelbase: 2,
            maxSteerAngle: Math.PI / 2));

    [Theory]
    [InlineData(0, 4)]
    [InlineData(3.2, 4)]
    [InlineData(1, 0)]
    [InlineData(1, double.PositiveInfinity)]
    public void Constructor_TowbarOutOfRange_Throws(
        double maxTowbarAngle,
        double towbarLength)
        => Assert.Throws<ArgumentOutOfRangeException>(() => new TugInfo(
            MotionModel.DifferentialDrive,
            hitchOffset: 0,
            maxTowbarAngle: maxTowbarAngle,
            towbarLength: towbarLength));

    [Theory]
    [InlineData(1.0, null)]
    [InlineData(null, 4.0)]
    public void Constructor_TowbarWithoutItsLengthOrMaxAngle_Throws(
        double? maxTowbarAngle,
        double? towbarLength)
        => Assert.Throws<ArgumentException>(() => new TugInfo(
            MotionModel.DifferentialDrive,
            hitchOffset: 0,
            maxTowbarAngle: maxTowbarAngle,
            towbarLength: towbarLength));

    private static TugInfo CreateTowbarTug()
        => new(
            MotionModel.DifferentialDrive,
            hitchOffset: 2,
            maxTowbarAngle: 1,
            towbarLength: 4);
}