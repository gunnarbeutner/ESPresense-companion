using ESPresense.Extensions;
using ESPresense.Models;
using MathNet.Numerics.LinearAlgebra;
using MathNet.Numerics.Optimization;
using MathNet.Spatial.Euclidean;
using Serilog;

namespace ESPresense.Locators;

public class NelderMeadMultilateralizer : ILocate
{
    private readonly Device _device;
    private readonly Floor _floor;
    private readonly State _state;

    public NelderMeadMultilateralizer(Device device, Floor floor, State state)
    {
        _device = device;
        _floor = floor;
        _state = state;
    }

    public bool Locate(Scenario scenario)
    {
        double Error(IList<double> x, DeviceNode dn) => new Point3D(x[0], x[1], x[2]).DistanceTo(dn.Node!.Location) * x[3] - dn.AdjustedDistance(new Point2D(x[0], x[1]));

        var confidence = scenario.Confidence;

        var nodes = _device.Nodes.Values.Where(a => a.Current && (a.Node?.Floors?.Contains(_floor) ?? false) && a.Distance < a.Node?.MaxDistance).OrderByDescending(a => a.Rssi).ToArray();
        var pos = nodes.Select(a => a.Node!.Location).ToArray();

        scenario.Minimum = nodes.Min(a => (double?)a.Distance);
        scenario.LastHit = nodes.Max(a => a.LastHit);
        scenario.Fixes = pos.Length;

        if (pos.Length <= 1)
        {
            scenario.Room = null;
            scenario.Confidence = 0;
            scenario.Error = null;
            scenario.Floor = null;
            return false;
        }

        scenario.Floor = _floor;

        var guess = confidence < 5
            ? Point3D.MidPoint(pos[0], pos[1])
            : scenario.Location;
        try
        {
            if (pos.Length < 3 || _floor.Bounds == null)
            {
                confidence = 1;
                scenario.Location = guess;
            }
            else
            {
                var initialGuess = Vector<double>.Build.DenseOfArray(new[]
                {
                    Math.Max(_floor.Bounds[0].X, Math.Min(_floor.Bounds[1].X, guess.X)),
                    Math.Max(_floor.Bounds[0].Y, Math.Min(_floor.Bounds[1].Y, guess.Y)),
                    Math.Max(_floor.Bounds[0].Z, Math.Min(_floor.Bounds[1].Z, guess.Z)),
                    scenario.Scale ?? 1.0
                });
                var currentRoom = _floor.Rooms.Values.Where(a => a.Polygon?.EnclosesPoint(new Point2D(initialGuess[0], initialGuess[1])) ?? false).FirstOrDefault();
                Room allowedRoom = null;
                for (int stage = 0; stage < 2; stage++)
                {
                    if (stage == 1)
                        allowedRoom = currentRoom;
                    var ClosestPointOnPolygon = (Polygon2D polygon, Point2D point) => polygon.Edges.Select(a => a.ClosestPointTo(point)).OrderBy(a => a.DistanceTo(point)).First();
                    //var ClosestPointInsidePolygon = (Polygon2D polygon, Point2D point) => {
                    //    var resultPoint = ClosestPointOnPolygon(polygon, point);
                    //    foreach (var epsilon in new(double X, double Y)[] { (-0.01, -0.01), (-0.01, 0), (-0.01, 0.01), (0, -0.01), (0, 0.01), (0.01, -0.01), (0.01, 0), (0.01, 0.01) }) {
                    //        var newPoint = resultPoint + new Vector2D(epsilon.X, epsilon.Y);
                    //        if (polygon.EnclosesPoint(newPoint)) return newPoint;
                    //    }
                    //    return resultPoint;
                    //};
                    var obj = ObjectiveFunction.Value(
                        x =>
                        {
                            var point = new Point2D(x[0], x[1]);
                            var distanceToRoom = 0d;
                            var allowedRooms = allowedRoom == null ? _floor.Rooms.Values : Enumerable.Repeat(allowedRoom, 1);
                            if (!allowedRooms.Any(a => a.Polygon?.EnclosesPoint(point) ?? false))
                                distanceToRoom = 0.1 + allowedRooms.Select(a => ClosestPointOnPolygon(a.Polygon, point).DistanceTo(point)).Min();
                            var approxDistanceFromBoundingBox = distanceToRoom
                                - Math.Min(0, x[3] - 0.5)
                                - Math.Min(0, 1.5 - x[3]);
                            return (approxDistanceFromBoundingBox > 0 ? Math.Pow(5, 1 + approxDistanceFromBoundingBox) : 0) + Math.Pow(5 * (1 - x[3]), 2) + nodes
                                .Select((dn, i) => new { err = Error(x, dn), weight = _state?.Weighting?.Get(i, nodes.Length) ?? 1.0 })
                                .Average(a => a.weight * Math.Pow(a.err, 2));
                        });

                    var centroid = Point3D.Centroid(nodes.Select(n => n.Node!.Location).Take(3)).ToVector();
                    var vectorToCentroid = centroid.Subtract(initialGuess.SubVector(0, 3)).Normalize(2);
                    var scaleDelta = 0.05 * initialGuess[3];
                    var initialPerturbation = Vector<double>.Build.DenseOfEnumerable(vectorToCentroid.Append(scaleDelta));
                    var solver = new NelderMeadSimplex(1e-7, 10000);
                    var result = solver.FindMinimum(obj, initialGuess, initialPerturbation);
                    var minimizingPoint = result.MinimizingPoint;
                    minimizingPoint[2] = Math.Min(_floor.Bounds[1].Z, Math.Max(_floor.Bounds[0].Z, minimizingPoint[2]));
                    minimizingPoint[3] = Math.Min(1.5, Math.Max(0.5, minimizingPoint[3]));
                    var newRoom = _floor.Rooms.Values.Where(a => a.Polygon?.EnclosesPoint(new Point2D(minimizingPoint[0], minimizingPoint[1])) ?? false).FirstOrDefault();
                    if (stage == 0 && currentRoom != null && newRoom != currentRoom && scenario.TransitionAttempts < 10) {
                        Console.WriteLine("Transition blocked for {0} from {1} to {2} - {3}", _device.Name, currentRoom.Name, newRoom.Name, scenario.TransitionAttempts);
                        scenario.TransitionAttempts++;
                        continue;
                    }
                    if (_device.Name == "Gunnar iPhone" && newRoom.Name == "Bedroom") {
                        Console.WriteLine("---");
                        Console.WriteLine("stage: {0}, min: {1}, err: {2}", stage, minimizingPoint, result.FunctionInfoAtMinimum.Value);
                    }
                    if (stage == 0)
                        scenario.TransitionAttempts = 0;
                    scenario.Location = new Point3D(minimizingPoint[0], minimizingPoint[1], minimizingPoint[2]);
                    scenario.Scale = minimizingPoint[3];
                    scenario.Fixes = pos.Length;
                    scenario.Error = result.FunctionInfoAtMinimum.Value;
                    scenario.Iterations = result switch
                    {
                        MinimizationWithLineSearchResult mwl =>
                            mwl.IterationsWithNonTrivialLineSearch + mwl.TotalLineSearchIterations,
                        _ => result.Iterations
                    };

                    scenario.ReasonForExit = result.ReasonForExit;
                    confidence = (int)Math.Min(100, Math.Max(10, 100.0 - (Math.Pow(scenario.Minimum ?? 1, 2) + Math.Pow(10 * (1 - (scenario.Scale ?? 1)), 2) + (scenario.Minimum + result.FunctionInfoAtMinimum.Value ?? 10.00))));
                    break;
                }
            }
        }
        catch (MaximumIterationsException)
        {
            scenario.ReasonForExit = ExitCondition.ExceedIterations;
            confidence = 1;
            scenario.Location = guess;
        }
        catch (Exception ex)
        {
            confidence = 0;
            scenario.Location = new Point3D();
            Log.Error("Error finding location for {0}: {1}\n{2}", _device, ex.Message, ex.StackTrace);
        }

        scenario.Confidence = confidence;

        if (confidence <= 0) return false;
        if (Math.Abs(scenario.Location.DistanceTo(scenario.LastLocation)) < 0.1) return false;
        scenario.Room = _floor.Rooms.Values.FirstOrDefault(a => a.Polygon?.EnclosesPoint(scenario.Location.ToPoint2D()) ?? false);
        return true;
    }
}
