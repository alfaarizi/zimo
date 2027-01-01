using System.Collections.Immutable;
using Zimo.Planning.Vehicles;

namespace Zimo.Planning.MotionPrimitives;

/// <summary>
/// Represents a left turn with a constant-curvature arc and smooth entry and
/// exit transitions.
/// </summary>
/// <param name="Curvature">The arc curvature, in inverse meters.</param>
/// <param name="TransitionLength">
/// The combined distance traveled along both transition curves, in meters.
/// </param>
/// <param name="EntryStates">
/// The states along the entry transition, starting with the tug at the origin.
/// </param>
/// <param name="ExitStates">
/// The states along the exit transition, starting with the tug at the origin.
/// </param>
/// <remarks>
/// The transition curves provide continuous steering, following the
/// continuous-curvature turns of <c>steering_functions</c>.
/// </remarks>
internal sealed record ContinuousCurvatureTurn(
    double Curvature,
    double TransitionLength,
    ImmutableArray<ArticulatedVehicleState> EntryStates,
    ImmutableArray<ArticulatedVehicleState> ExitStates)
{
    /// <summary>
    /// Creates a continuous-curvature turn that maintains the specified
    /// towing angle along its constant-curvature arc.
    /// </summary>
    /// <param name="vehicle">
    /// The tug and aircraft, including their kinematic limits.
    /// </param>
    /// <param name="towingAngle">
    /// The towing angle to maintain, in radians.
    /// </param>
    /// <param name="maxStepLength">
    /// The maximum distance between states, in meters.
    /// </param>
    /// <returns>
    /// The generated turn, or <see langword="null"/> if no transition is found
    /// within the vehicle's limits.
    /// </returns>
    public static ContinuousCurvatureTurn? Create(
        ArticulatedVehicle vehicle,
        double towingAngle,
        double maxStepLength)
    {
        var tugInfo = vehicle.TugInfo;
        var (wheelbase, maxTowingAngle) = (
            vehicle.AircraftInfo.Wheelbase,
            vehicle.AircraftInfo.MaxTowingAngle);

        // Up to this angle, larger hitch angles require more curvature to maintain.
        var maxHitchAngle = Math.Min(
            vehicle.MaxHitchAngle,
            Math.Acos(Math.Clamp(
                -tugInfo.HitchOffset / (tugInfo.TowbarLength ?? wheelbase), 0, 1)));

        // Reserves curvature capacity to change the hitch angle during transitions.
        const double MaxHoldingShare = 0.9;
        const double ReductionFactor = 0.9;
        while (ComputeHoldingCurvature(maxHitchAngle)
            > MaxHoldingShare * tugInfo.MaxCurvature)
            maxHitchAngle *= ReductionFactor;

        var arcState = vehicle.GetSteadyState(towingAngle);
        var hitchAngle = vehicle.GetHitchAngle(arcState);
        if (Math.Abs(hitchAngle) > maxHitchAngle
            || CreateTransitionCurve(default, arcState) is not { } entryCurve
            || CreateTransitionCurve(arcState, default) is not { } exitCurve)
            return null;

        return new(
            ComputeHoldingCurvature(hitchAngle),
            entryCurve.Length + exitCurve.Length,
            entryCurve.States,
            exitCurve.States);

        // At unit speed, the yaw rate is the path curvature.
        double ComputeHoldingCurvature(double heldHitchAngle)
            => vehicle.ComputeYawRate(heldHitchAngle, speed: 1, hitchAngleRate: 0);

        // Generates the transition from a straight line to the arc, or from the arc
        // back to a straight line. Returns null if the towing angle would exceed its
        // limit or the target state is not reached.
        (double Length, ImmutableArray<ArticulatedVehicleState> States)?
            CreateTransitionCurve(
                ArticulatedVehicleState startState,
                ArticulatedVehicleState endState)
        {
            List<ArticulatedVehicleState> states = [startState];
            if (tugInfo.TowbarLength is null)
                return (Steer(states, endState.TowingAngle, 1), [.. states]);

            // The towing angle lags behind the towbar angle. Overshooting the target
            // towbar angle allows both angles to reach their targets together.
            var endTowbarAngle = endState.TowbarAngle;
            var towbarAngleLimit = Math.CopySign(
                maxHitchAngle,
                endTowbarAngle - startState.TowbarAngle);
            var (length, peakLength, peakStateCount) = (0.0, 0.0, 0);

            // Smaller, longer swings reduce the peak towing angle.
            const int MaxLengthScale = 8;
            for (var lengthScale = 1;
                lengthScale <= MaxLengthScale;
                lengthScale *= 2)
            {
                // Uses single shooting with the Anderson-Björck method to find a
                // towbar swing between one that undershoots the target towing angle
                // and one that overshoots it.
                var (swing, otherSwing) = (1.0, 0.0);
                var overshoot = SwingTowbar(swing, lengthScale);
                var otherOvershoot = overshoot > 1e-9
                    ? SwingTowbar(otherSwing, lengthScale)
                    : 0;
                if (otherOvershoot > 0)
                    return null;

                const double MaxSwing = 16;

                // Expands the swing until it brackets the target.
                while (overshoot < 0)
                {
                    if (swing >= MaxSwing)
                        return null;

                    (otherSwing, otherOvershoot) = (swing, overshoot);
                    swing *= 2;
                    overshoot = SwingTowbar(swing, lengthScale);
                }

                // Refines the bracket using the Anderson-Björck method.
                while (Math.Abs(overshoot) > 1e-9
                    && Math.Abs(swing - otherSwing) > 1e-9)
                {
                    var nextSwing = swing
                        - overshoot * (swing - otherSwing)
                            / (overshoot - otherOvershoot);
                    var nextOvershoot = SwingTowbar(nextSwing, lengthScale);
                    if (nextOvershoot * overshoot < 0)
                        (otherSwing, otherOvershoot) = (swing, overshoot);
                    else
                        otherOvershoot *= nextOvershoot / overshoot < 1
                            ? 1 - nextOvershoot / overshoot
                            : 0.5;
                    (swing, overshoot) = (nextSwing, nextOvershoot);
                }
                // Allows a small tolerance for shooting and rounding error.
                if (states.TrueForAll(
                    state => Math.Abs(state.TowingAngle) <= maxTowingAngle + 1e-9))
                    return (length, [.. states]);
            }
            return null;

            // Swings the towbar toward its limit, then returns it to the target
            // angle. A swing above one holds the peak for the excess, in aircraft
            // wheelbases. Returns the signed towing-angle overshoot at the end.
            double SwingTowbar(double swing, int lengthScale)
            {
                var peakTowbarAngle = endTowbarAngle + Math.Min(swing, 1)
                    / lengthScale * (towbarAngleLimit - endTowbarAngle);
                // Recomputes the swing path when its peak angle changes.
                if (swing <= 1)
                {
                    states.RemoveRange(1, states.Count - 1);
                    peakLength = Steer(states, peakTowbarAngle, lengthScale);
                    peakStateCount = states.Count;
                }
                states.RemoveRange(peakStateCount, states.Count - peakStateCount);

                // Holds the peak angle for additional travel when the swing exceeds
                // one.
                var holdLength = wheelbase * Math.Max(swing - 1, 0);
                var stepCount = Math.Ceiling(holdLength / maxStepLength);
                var yawRate = vehicle.ComputeYawRate(
                    peakTowbarAngle, speed: holdLength, hitchAngleRate: 0);
                for (var stepIndex = 0; stepIndex < stepCount; stepIndex++)
                    states.Add(vehicle.Propagate(
                        states[^1],
                        1 / stepCount,
                        speed: holdLength,
                        yawRate,
                        yawRate,
                        yawRate));
                length = peakLength + holdLength
                    + Steer(states, endTowbarAngle, lengthScale);
                return (states[^1].TowingAngle - endState.TowingAngle)
                    * Math.Sign(towbarAngleLimit);
            }
        }

        // Changes the hitch angle using a smooth-step profile. Chooses the shortest
        // distance permitted by the steering limit, scaled by lengthScale. Rotates
        // in place when the tug has no curvature limit. Returns the distance.
        double Steer(
            List<ArticulatedVehicleState> states,
            double endHitchAngle,
            int lengthScale)
        {
            var startHitchAngle = vehicle.GetHitchAngle(states[^1]);
            var hitchAngleChange = endHitchAngle - startHitchAngle;
            var length = 0.0;
            if (double.IsFinite(tugInfo.MaxCurvature))
            {
                // Samples the smooth-step profile to find the minimum travel
                // distance required to respect the maximum curvature.
                const int SampleCount = 32;
                for (var sampleIndex = 1; sampleIndex < SampleCount; sampleIndex++)
                {
                    var progress = (double)sampleIndex / SampleCount;
                    var maxHitchAngleRate = vehicle.ComputeHitchAngleRate(
                        startHitchAngle + hitchAngleChange * SmoothStep(progress),
                        speed: 1,
                        Math.CopySign(tugInfo.MaxCurvature, hitchAngleChange));
                    length = Math.Max(
                        length,
                        hitchAngleChange * SmoothStepDerivative(progress)
                            / maxHitchAngleRate);
                }
                length *= lengthScale;
            }

            // Maximum change in hitch angle between consecutive states, in radians.
            const double MaxStepAngle = 0.1;
            var stepCount = (int)Math.Ceiling(Math.Max(
                length / maxStepLength,
                SmoothStepDerivative(0.5) * Math.Abs(hitchAngleChange)
                    / MaxStepAngle));

            // Uses unit total duration, making the speed equal to the travel length.
            var duration = 1.0 / stepCount;
            var endYawRate = ComputeYawRateAt(0);
            for (var stepIndex = 0; stepIndex < stepCount; stepIndex++)
            {
                var startYawRate = endYawRate;
                var middleYawRate = ComputeYawRateAt(stepIndex + 0.5);
                endYawRate = ComputeYawRateAt(stepIndex + 1);
                var hitchAngle = ComputeHitchAngleAt(stepIndex + 1);

                // Without a towbar, the hitch angle is the towing angle.
                states.Add(tugInfo.TowbarLength is null
                    ? new(
                        states[^1].TugPose.MoveAlongCurve(
                            duration,
                            length,
                            startYawRate,
                            middleYawRate,
                            endYawRate),
                        hitchAngle)
                    : vehicle.Propagate(
                        states[^1],
                        duration,
                        length,
                        startYawRate,
                        middleYawRate,
                        endYawRate) with
                    {
                        TowbarAngle = hitchAngle
                    });
            }
            return length;

            // Evaluates the smooth-step profile backward from the target so the
            // final state reaches the requested hitch angle exactly.
            double ComputeHitchAngleAt(double step)
                => endHitchAngle
                    - hitchAngleChange * SmoothStep(1 - step / stepCount);

            double ComputeYawRateAt(double step)
                => vehicle.ComputeYawRate(
                    ComputeHitchAngleAt(step),
                    length,
                    hitchAngleChange * SmoothStepDerivative(step / stepCount));
        }

        static double SmoothStep(double progress)
            => progress * progress * (3 - 2 * progress);

        static double SmoothStepDerivative(double progress)
            => 6 * progress * (1 - progress);
    }

    /// <summary>
    /// Computes a lower bound on the tug distance required to turn the aircraft,
    /// aligned before and after, without exceeding <paramref name="towingAngle"/>.
    /// </summary>
    /// <returns>
    /// The lower bound in meters, or zero when a towbar is present.
    /// </returns>
    public static double ComputeLeastLength(
        ArticulatedVehicle vehicle,
        double towingAngle,
        double turnAngle)
        => vehicle.TugInfo.TowbarLength is null
            ? turnAngle / vehicle.ComputeYawRate(
                towingAngle, speed: 1, hitchAngleRate: 0)
            : 0;
}