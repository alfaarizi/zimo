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
        var tug = Playground.Load().Tugs["front-steer-towbarless"];
        var meanCotangent = (1 / Math.Tan(double.DegreesToRadians(70))
            + 1 / Math.Tan(double.DegreesToRadians(43))) / 2;

        Assert.Equal(tug.Wheelbase * meanCotangent, 1 / tug.MaxCurvature, 0.005);
    }

    [Fact]
    public void MaxCurvature_DifferentialDriveTug_IsInfinite()
    {
        var tug = Playground.Load().Tugs["differential-drive-towbarless"];

        Assert.Equal(double.PositiveInfinity, tug.MaxCurvature);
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
            maxSteerAngle: 45));

    [Fact]
    public void Constructor_SteerAngleOfNinetyDegrees_Throws()
        => Assert.Throws<ArgumentOutOfRangeException>(() => new TugInfo(
            MotionModel.Ackermann,
            hitchOffset: 0,
            wheelbase: 2,
            maxSteerAngle: 90));

    [Fact]
    public void Constructor_ZeroTowbarAngle_Throws()
        => Assert.Throws<ArgumentOutOfRangeException>(() => new TugInfo(
            MotionModel.DifferentialDrive,
            hitchOffset: 0,
            maxTowbarAngle: 0));
}