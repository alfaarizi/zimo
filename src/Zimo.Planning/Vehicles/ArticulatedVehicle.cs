using Zimo.Assets;
using Zimo.Core.Numerics;

namespace Zimo.Planning.Vehicles;

/// <summary>Represents a tug and aircraft coupled directly or by a towbar.</summary>
/// <remarks>
/// Follows the tractor-trailer representation used in swept-path tools and
/// n-trailer kinematics.
/// </remarks>
public sealed record ArticulatedVehicle
{
    // Margin below the hitch angle limit, in radians, to account for
    // second-order integration error.
    private const double LimitMargin = 1e-4;

    // Caches the aircraft wheelbase for state propagation.
    private readonly double _aircraftWheelbase;

    /// <summary>Gets the tug geometry and kinematic limits.</summary>
    public TugInfo Tug { get; }

    /// <summary>
    /// Gets the aircraft's landing gear, defining its axle at the main gear
    /// center and its hitch at the towed gear.
    /// </summary>
    public LandingGear LandingGear { get; }

    /// <summary>
    /// Gets the maximum towed gear angle to either side of the aircraft's
    /// centerline, in degrees, as specified in the aircraft maintenance manual.
    /// </summary>
    public double MaxTowingAngle { get; }

    /// <summary>
    /// Gets the towbar length from the tug hitch to the towed gear axle, in
    /// meters, or <see langword="null"/> for towbarless towing.
    /// </summary>
    public double? TowbarLength { get; }

    /// <summary>
    /// Initializes a new instance of the <see cref="ArticulatedVehicle"/> record.
    /// </summary>
    /// <exception cref="ArgumentNullException">
    /// <paramref name="tug"/> is <see langword="null"/>.
    /// </exception>
    /// <exception cref="ArgumentException">
    /// <paramref name="landingGear"/> does not have a positive wheelbase, or
    /// <paramref name="towbarLength"/> does not match the tug's towing configuration.
    /// </exception>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="maxTowingAngle"/> is outside (0, 180], or a specified
    /// <paramref name="towbarLength"/> is not finite and positive.
    /// </exception>
    public ArticulatedVehicle(
        TugInfo tug,
        LandingGear landingGear,
        double maxTowingAngle,
        double? towbarLength = null)
    {
        ArgumentNullException.ThrowIfNull(tug);
        var aircraftWheelbase = landingGear.Wheelbase;
        if (aircraftWheelbase is not > 0)
            throw new ArgumentException(
                "The landing gear has no wheelbase.", nameof(landingGear));
        if (maxTowingAngle is not (> 0 and <= 180))
            throw new ArgumentOutOfRangeException(nameof(maxTowingAngle));
        if (towbarLength is not (null or (> 0 and < double.PositiveInfinity)))
            throw new ArgumentOutOfRangeException(nameof(towbarLength));
        if ((towbarLength is null) != (tug.MaxTowbarAngle is null))
            throw new ArgumentException(
                "A towbar length is needed exactly when the tug takes a towbar.",
                nameof(towbarLength));
        Tug = tug;
        LandingGear = landingGear;
        MaxTowingAngle = maxTowingAngle;
        TowbarLength = towbarLength;
        _aircraftWheelbase = aircraftWheelbase;
    }

    /// <summary>
    /// Couples a tug near the aircraft's towed gear, moving the tug's hitch, or
    /// its towbar's far end, onto the gear while keeping the tug's heading.
    /// </summary>
    /// <param name="tugPose">The tug's base link pose, near coupling.</param>
    /// <param name="aircraftPose">
    /// The pose at the main gear center, heading toward the towed gear.
    /// </param>
    /// <returns>The coupled state, with hitch angles in [-π, π].</returns>
    /// <remarks>
    /// The towbar pivots at the tug's hitch, so it reaches the gear from the
    /// tug's side. <see cref="GetAircraftPose"/> of the state returns
    /// <paramref name="aircraftPose"/>.
    /// </remarks>
    public ArticulatedVehicleState Couple(Pose2d tugPose, Pose2d aircraftPose)
    {
        // The leading unit's heading, the tug's or its towbar's, and the hitch.
        var heading = tugPose.Theta;
        var hitch = aircraftPose.TransformPoint(new(_aircraftWheelbase, 0));
        if (TowbarLength is { } towbarLength)
        {
            var toHitch = tugPose.TransformPoint(new(-Tug.HitchOffset, 0)) - hitch;
            heading = Math.Atan2(toHitch.Y, toHitch.X);
            var (sin, cos) = Math.SinCos(heading);
            hitch += towbarLength * new Point2d(cos, sin);
        }

        return new(
            tugPose with
            {
                X = hitch.X + Tug.HitchOffset * tugPose.CosTheta,
                Y = hitch.Y + Tug.HitchOffset * tugPose.SinTheta
            },
            Math.IEEERemainder(heading - aircraftPose.Theta, Math.Tau),
            Math.IEEERemainder(tugPose.Theta - heading, Math.Tau));
    }

    /// <summary>
    /// Tests whether the hitch angles satisfy the vehicle's kinematic limits.
    /// </summary>
    /// <remarks>
    /// Normalizes angles to [-pi, pi] before comparison.
    /// <see cref="Propagate"/> does not enforce these limits.
    /// Based on MoveIt's RobotState::satisfiesBounds.
    /// </remarks>
    public bool IsWithinLimits(in ArticulatedVehicleState state)
    {
        return IsWithin(state.TowingAngle, MaxTowingAngle)
            && (Tug.MaxTowbarAngle is not { } maxTowbarAngle
                || IsWithin(state.TowbarAngle, maxTowbarAngle));

        // Tests whether the normalized angle satisfies a symmetric angular limit.
        // The angle is in radians and the limit is in degrees.
        static bool IsWithin(double angle, double maxAngle)
            => Math.Abs(Math.IEEERemainder(angle, Math.Tau))
                <= double.DegreesToRadians(maxAngle);
    }

    /// <summary>
    /// Clamps the commanded yaw rate to satisfy the tug's curvature limit
    /// and the vehicle's hitch angle limits.
    /// </summary>
    /// <param name="state">The initial vehicle state.</param>
    /// <param name="step">The positive integration step.</param>
    /// <param name="speed">The signed longitudinal speed, in meters per second.</param>
    /// <param name="yawRate">The commanded yaw rate, in radians per second.</param>
    /// <returns>
    /// The nearest feasible yaw rate, or <see langword="null"/> if none exists.
    /// </returns>
    /// <remarks>
    /// Uses first-order hitch angle predictions with an inward safety margin.
    /// Allows existing limit violations only if they do not increase.
    /// Based on ros2_control's joint limiters.
    /// </remarks>
    public double? EnforceLimits(
        in ArticulatedVehicleState state,
        double step,
        double speed,
        double yawRate)
    {
        var maxYawRate = double.IsFinite(Tug.MaxCurvature)
            ? Tug.MaxCurvature * Math.Abs(speed)
            : double.PositiveInfinity;
        var (minimum, maximum) = (-maxYawRate, maxYawRate);
        var speedRates = ComputeAngleRates(state, speed, 0);
        var unitYawRates = ComputeAngleRates(state, 0, 1);
        Bound(
            state.TowingAngle,
            speedRates.TowingAngleRate,
            unitYawRates.TowingAngleRate,
            MaxTowingAngle);
        if (Tug.MaxTowbarAngle is { } maxTowbarAngle)
            Bound(
                state.TowbarAngle,
                speedRates.TowbarAngleRate,
                unitYawRates.TowbarAngleRate,
                maxTowbarAngle);
        return minimum <= maximum ? Math.Clamp(yawRate, minimum, maximum) : null;

        // Restricts the feasible yaw rate interval using the hitch angle's
        // first-order prediction.
        void Bound(
            double angle,
            double speedRate,
            double unitYawRate,
            double maxAngle)
        {
            // A 180-degree limit permits every normalized angle.
            if (maxAngle >= 180)
                return;

            angle = Math.IEEERemainder(angle, Math.Tau);
            var limit = double.DegreesToRadians(maxAngle) - LimitMargin;
            var low = (Math.Min(-limit, angle) - angle) / step - speedRate;
            var high = (Math.Max(limit, angle) - angle) / step - speedRate;
            if (unitYawRate == 0)
            {
                if (low > 0 || high < 0)
                    (minimum, maximum) = (1, 0);
                return;
            }
            var (fromLow, fromHigh) = (low / unitYawRate, high / unitYawRate);
            minimum = Math.Max(minimum, Math.Min(fromLow, fromHigh));
            maximum = Math.Min(maximum, Math.Max(fromLow, fromHigh));
        }
    }

    /// <summary>
    /// Propagates the vehicle state at constant tug speed with a quadratically
    /// interpolated yaw rate.
    /// </summary>
    /// <param name="state">The initial vehicle state.</param>
    /// <param name="step">The integration step, in seconds for time-based motion.</param>
    /// <param name="speed">The signed longitudinal speed, in meters per second.</param>
    /// <param name="startYawRate">The initial yaw rate, in radians per second.</param>
    /// <param name="middleYawRate">The midpoint yaw rate, in radians per second.</param>
    /// <param name="endYawRate">The final yaw rate, in radians per second.</param>
    /// <remarks>
    /// Integrates tug heading analytically, position using Simpson's rule,
    /// and hitch angles using fourth-order Runge-Kutta (RK4).
    /// At unit speed, the step represents signed travel distance and yaw rate
    /// represents curvature. At zero speed and unit yaw rate, the step represents
    /// in-place rotation of a differential-drive tug, in radians.
    /// This does not enforce kinematic limits or check collisions.
    /// Named after OMPL's state propagator.
    /// </remarks>
    public ArticulatedVehicleState Propagate(
        in ArticulatedVehicleState state,
        double step,
        double speed,
        double startYawRate,
        double middleYawRate,
        double endYawRate)
    {
        var tugPose = state.TugPose;
        var middleTheta = tugPose.Theta
            + step / 24 * (5 * startYawRate + 8 * middleYawRate - endYawRate);
        var endTheta = tugPose.Theta
            + step / 6 * (startYawRate + 4 * middleYawRate + endYawRate);
        var (middleSin, middleCos) = Math.SinCos(middleTheta);
        var endPose = new Pose2d(0, 0, endTheta);
        var sixthStep = step / 6;
        var sixthTravel = speed * sixthStep;

        var halfStep = step / 2;
        var k1 = ComputeAngleRates(state, speed, startYawRate);
        var k2 = ComputeAngleRates(
            AddAngles(state, halfStep, k1), speed, middleYawRate);
        var k3 = ComputeAngleRates(
            AddAngles(state, halfStep, k2), speed, middleYawRate);
        var k4 = ComputeAngleRates(AddAngles(state, step, k3), speed, endYawRate);
        var rates = (
            k1.TowingAngleRate
                + 2 * (k2.TowingAngleRate + k3.TowingAngleRate)
                + k4.TowingAngleRate,
            k1.TowbarAngleRate
                + 2 * (k2.TowbarAngleRate + k3.TowbarAngleRate)
                + k4.TowbarAngleRate);
        return AddAngles(state, sixthStep, rates) with
        {
            TugPose = endPose with
            {
                X = tugPose.X + sixthTravel
                    * (tugPose.CosTheta + 4 * middleCos + endPose.CosTheta),
                Y = tugPose.Y + sixthTravel
                    * (tugPose.SinTheta + 4 * middleSin + endPose.SinTheta)
            }
        };

        static ArticulatedVehicleState AddAngles(
            in ArticulatedVehicleState state,
            double scale,
            (double TowingAngleRate, double TowbarAngleRate) rates)
            => state with
            {
                TowingAngle = state.TowingAngle + scale * rates.TowingAngleRate,
                TowbarAngle = state.TowbarAngle + scale * rates.TowbarAngleRate
            };
    }

    /// <summary>
    /// Returns the aircraft pose at its main gear center, heading toward
    /// the towed gear.
    /// </summary>
    public Pose2d GetAircraftPose(in ArticulatedVehicleState state)
    {
        var tugPose = state.TugPose;
        var towedGear = tugPose.TransformPoint(new(-Tug.HitchOffset, 0));
        var heading = tugPose.Theta;
        if (TowbarLength is { } towbarLength)
        {
            heading -= state.TowbarAngle;
            var (sin, cos) = Math.SinCos(heading);
            towedGear -= towbarLength * new Point2d(cos, sin);
        }

        var aircraftPose = new Pose2d(0, 0, heading - state.TowingAngle);
        return aircraftPose with
        {
            X = towedGear.X - _aircraftWheelbase * aircraftPose.CosTheta,
            Y = towedGear.Y - _aircraftWheelbase * aircraftPose.SinTheta
        };
    }

    // Computes hitch angle rates assuming no lateral slip at each towed axle.
    // Based on Altafini's n-trailer model with Michałek's off-axle hitches.
    private (double TowingAngleRate, double TowbarAngleRate) ComputeAngleRates(
        in ArticulatedVehicleState state,
        double speed,
        double yawRate)
    {
        // Uses the towbar as the leading unit when present, otherwise the tug.
        var (leadingSpeed, leadingYawRate) = TowbarLength is { } towbarLength
            ? ComputeTowedVelocity(
                speed,
                yawRate,
                Tug.HitchOffset,
                towbarLength,
                state.TowbarAngle)
            : (speed, yawRate);
        var (_, aircraftYawRate) = ComputeTowedVelocity(
            leadingSpeed,
            leadingYawRate,
            TowbarLength is null ? Tug.HitchOffset : 0,
            _aircraftWheelbase,
            state.TowingAngle);
        return (leadingYawRate - aircraftYawRate, yawRate - leadingYawRate);

        // Computes the towed axle speed and yaw rate from the leading unit's motion.
        // The hitch offset is positive behind the leading axle.
        static (double Speed, double YawRate) ComputeTowedVelocity(
            double speed,
            double yawRate,
            double hitchOffset,
            double length,
            double hitchAngle)
        {
            var (sin, cos) = Math.SinCos(hitchAngle);
            return (
                speed * cos + hitchOffset * yawRate * sin,
                (speed * sin - hitchOffset * yawRate * cos) / length);
        }
    }
}