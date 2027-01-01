using System.Collections.Immutable;
using System.Runtime.InteropServices;
using Zimo.Core.Numerics;
using Zimo.Planning.Vehicles;

namespace Zimo.Planning.MotionPrimitives;

/// <summary>
/// Generates motion primitives for a tug towing an aircraft.
/// </summary>
/// <remarks>
/// Each turn consists of an entry line, a continuous-curvature turn, and an
/// exit line. Based on the line, arc and line of Nav2's lattice generator.
/// </remarks>
internal static class MotionPrimitiveGenerator
{
    /// <summary>
    /// Generates a straight drive from each heading and the shortest turns found to
    /// the four neighboring headings on either side.
    /// </summary>
    /// <param name="vehicle">
    /// The tug and aircraft, including their kinematic limits.
    /// </param>
    /// <param name="cellSize">The grid cell size, in meters.</param>
    /// <returns>The generated motion primitives for all headings.</returns>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="cellSize"/> is not positive.
    /// </exception>
    /// <exception cref="ArgumentException">
    /// No feasible turn is found for a required heading transition.
    /// </exception>
    public static ImmutableArray<MotionPrimitive> Generate(
        ArticulatedVehicle vehicle,
        double cellSize)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(cellSize);

        // Maximum distance between consecutive states, in meters.
        const double MaxStepLength = 0.25;

        // Samples towing angles from the widest turn to the tightest. Turns are
        // created lazily and shared by heading transitions that use the same towing
        // angle. Past 90 degrees, the aircraft turns less per meter again.
        const int TurnCount = 32;
        var maxTowingAngle = Math.Min(
            vehicle.AircraftInfo.MaxTowingAngle, Math.PI / 2);
        var turns = new Lazy<ContinuousCurvatureTurn?>[TurnCount];
        for (var turnIndex = 0; turnIndex < TurnCount; turnIndex++)
        {
            var towingAngle = GetTowingAngle(turnIndex);
            turns[turnIndex] = new(() => ContinuousCurvatureTurn.Create(
                vehicle, towingAngle, MaxStepLength));
        }

        var headingCells = MotionPrimitive.HeadingCells;
        var headingCount = headingCells.Length;

        // Aircraft offset from the tug origin when both are aligned.
        var aircraftOffset = vehicle.GetAircraftPose(default).X;
        List<MotionPrimitive> primitives = [];
        List<ArticulatedVehicleState> states = [];

        // Generates one quarter of the headings. Remaining quarters are rotations.
        const int QuarterCount = 4;

        // Considers heading changes up to 90 degrees in either direction.
        const int MaxHeadingChange = 4;

        for (var headingIndex = 0;
            headingIndex < headingCount / QuarterCount;
            headingIndex++)
        {
            var headingCell = headingCells[headingIndex];
            // Places the aircraft at the origin with the tug aligned ahead of it.
            var startState = new ArticulatedVehicleState(
                new Pose2d(0, 0, Math.Atan2(headingCell.Y, headingCell.X))
                    .MoveAlongArc(-aircraftOffset, 0),
                0);
            var length = cellSize * headingCell.ToPoint2d().Length();
            states.Clear();
            states.Add(startState);
            AppendArc(length, arcAngle: 0);
            AddPrimitives(headingIndex, headingIndex, length);
            for (var endHeadingIndex = headingIndex + 1;
                endHeadingIndex <= headingIndex + MaxHeadingChange;
                endHeadingIndex++)
                AddShortestTurns(startState, headingIndex, endHeadingIndex);
        }
        return [.. primitives];

        double GetTowingAngle(int turnIndex)
            => maxTowingAngle * (turnIndex + 1) / TurnCount;

        // Appends an arc at constant articulation angles, or a line when its angle
        // is zero.
        void AppendArc(double length, double arcAngle)
        {
            // Omits steps for distances within the rounding tolerance.
            var stepCount = Math.Ceiling(length / MaxStepLength - 1e-9);
            var step = default(Pose2d).MoveAlongArc(
                length / stepCount,
                arcAngle / stepCount);
            for (var stepIndex = 0; stepIndex < stepCount; stepIndex++)
                states.Add(states[^1] with
                {
                    TugPose = states[^1].TugPose.TransformPose(step)
                });
        }

        // Generates the shortest left turn found and its mirrored right turn.
        void AddShortestTurns(
            ArticulatedVehicleState startState,
            int startHeadingIndex,
            int endHeadingIndex)
        {
            var startCellOffset
                = cellSize * headingCells[startHeadingIndex].ToPoint2d();
            var endCellOffset
                = cellSize * headingCells[endHeadingIndex].ToPoint2d();
            var neighborCellOffset
                = cellSize * headingCells[startHeadingIndex + 1].ToPoint2d();
            var (startOffsetLength, endOffsetLength)
                = (startCellOffset.Length(), endCellOffset.Length());
            var cross = Point2d.Cross(startCellOffset, endCellOffset);
            var turnAngle = Math.Atan2(
                cross,
                Point2d.Dot(startCellOffset, endCellOffset));

            var shortest = (
                Turn: (ContinuousCurvatureTurn?)null,
                Length: double.PositiveInfinity,
                StartStraightLength: 0.0,
                ArcLength: 0.0,
                EndStraightLength: 0.0);
            for (var turnIndex = TurnCount - 1; turnIndex >= 0; turnIndex--)
            {
                // No wider turn can improve the current shortest solution.
                if (ContinuousCurvatureTurn.ComputeLeastLength(
                    vehicle, GetTowingAngle(turnIndex), turnAngle)
                    > shortest.Length)
                    break;
                if (turns[turnIndex].Value is not { } turn)
                    continue;

                var (entryPose, exitPose)
                    = (turn.EntryStates[^1].TugPose, turn.ExitStates[^1].TugPose);
                var arcAngle = turnAngle - entryPose.Theta - exitPose.Theta;
                if (arcAngle < 0)
                    continue;

                var arcLength = arcAngle / turn.Curvature;
                var aircraftPosition = startState.TugPose
                    .TransformPose(entryPose.MoveAlongArc(arcLength, arcAngle))
                    .TransformPose(exitPose)
                    .TransformPoint(new(aircraftOffset, 0));

                // The entry and exit lines align the aircraft with a grid cell. Each
                // is shorter than its heading offset, as dropping a whole offset
                // still ends on a cell. The parallelogram spanned by the two heading
                // offsets then determines the number of candidate cells, and
                // multiples of the neighboring heading's offset represent them all.
                var cellCount = cross / (cellSize * cellSize);
                for (var cellIndex = 0; cellIndex < cellCount; cellIndex++)
                {
                    var remainingOffset
                        = cellIndex * neighborCellOffset - aircraftPosition;
                    var startMultiple
                        = Point2d.Cross(remainingOffset, endCellOffset) / cross;
                    var endMultiple
                        = Point2d.Cross(startCellOffset, remainingOffset) / cross;
                    // Turns that end within rounding of a cell end on it.
                    var startStraightLength = startOffsetLength
                        * (startMultiple - Math.Floor(startMultiple + 1e-9));
                    var endStraightLength = endOffsetLength
                        * (endMultiple - Math.Floor(endMultiple + 1e-9));
                    var length = startStraightLength + turn.TransitionLength
                        + arcLength + endStraightLength;
                    if (length < shortest.Length)
                        shortest = (
                            turn,
                            length,
                            startStraightLength,
                            arcLength,
                            endStraightLength);
                }
            }
            if (shortest.Turn is not { } shortestTurn)
                throw new ArgumentException(
                    "No turn is found within the vehicle's limits.",
                    nameof(vehicle));

            // Builds the selected turn, then generates its mirrored copy.
            states.Clear();
            states.Add(startState);
            AppendArc(shortest.StartStraightLength, arcAngle: 0);
            AppendTransitionCurve(shortestTurn.EntryStates);
            AppendArc(
                shortest.ArcLength,
                shortest.ArcLength * shortestTurn.Curvature);
            AppendTransitionCurve(shortestTurn.ExitStates);
            AppendArc(shortest.EndStraightLength, arcAngle: 0);
            AddPrimitives(startHeadingIndex, endHeadingIndex, shortest.Length);
            for (var stateIndex = 0; stateIndex < states.Count; stateIndex++)
                states[stateIndex] = states[stateIndex].Mirror();
            AddPrimitives(
                headingCount - startHeadingIndex,
                headingCount - endHeadingIndex,
                shortest.Length);

            // Appends the transition states, transformed to continue from the last
            // tug pose.
            void AppendTransitionCurve(
                ImmutableArray<ArticulatedVehicleState> transitionStates)
            {
                var lastPose = states[^1].TugPose;
                foreach (var state in transitionStates.AsSpan()[1..])
                    states.Add(state.Transform(lastPose));
            }
        }

        // Rotates the drive into each quarter to generate the remaining headings.
        // Nav2's lattice generator uses reflection instead.
        void AddPrimitives(int startHeadingIndex, int endHeadingIndex, double length)
        {
            var aircraftPose = vehicle.GetAircraftPose(states[^1]);
            // Rotates every state, the end cell and the heading indices.
            for (var quarterIndex = 0; quarterIndex < QuarterCount; quarterIndex++)
            {
                var rotation = new Pose2d(0, 0, quarterIndex * Math.PI / 2);
                var headingIndexOffset = quarterIndex * headingCount / QuarterCount;
                var rotatedStates = new ArticulatedVehicleState[states.Count];
                for (var stateIndex = 0; stateIndex < states.Count; stateIndex++)
                    rotatedStates[stateIndex]
                        = states[stateIndex].Transform(rotation);
                var (endX, endY) = rotation.TransformPoint(
                    new(aircraftPose.X, aircraftPose.Y));
                primitives.Add(new(
                    (startHeadingIndex + headingIndexOffset) % headingCount,
                    new(
                        (int)Math.Round(endX / cellSize),
                        (int)Math.Round(endY / cellSize)),
                    (endHeadingIndex + headingIndexOffset) % headingCount,
                    length,
                    ImmutableCollectionsMarshal.AsImmutableArray(rotatedStates)));
            }
        }
    }
}