using ESPresense.Extensions;
using ESPresense.Models;
using MathNet.Numerics.LinearAlgebra;
using MathNet.Numerics.Optimization;
using MathNet.Spatial.Euclidean;
using Serilog;

namespace ESPresense.Optimizers;

public class RxAdjRssiOptimizer : IOptimizer
{
    private readonly State _state;

    public RxAdjRssiOptimizer(State state)
    {
        _state = state;
    }

    public string Name => "Rx Adj Rssi";

    public OptimizationResults Optimize(OptimizationSnapshot os)
    {

        OptimizationResults or = new();
        var optimization = _state.Config?.Optimization;

        var absorption = ((optimization?.AbsorptionMax - optimization?.AbsorptionMin) / 2d) + optimization?.AbsorptionMin ?? 3d;
        const int sectors = 4;

        foreach (var g in os.ByRx())
        {
            var rxNodes = g.Where(b => b.Current && b.Distance < b.Rx.MaxDistance).ToArray();
            var pos = rxNodes.Select(n => n.Rx.Location.DistanceTo(n.Tx.Location)).ToArray();

            double Distance(Vector<double> x, Measure dn) {
                var angle = new Vector2D(1, 0).SignedAngleTo(g.Key.Location.ToPoint2D().VectorTo(dn.Tx.Location.ToPoint2D()));
                var sector = (int)Math.Floor(angle.Degrees * sectors / 360d);
                return Math.Pow(10, (-59 - dn.Rssi + x[sector]) / (10.0d * absorption));
            }

            if (rxNodes.Length < 3) continue;

            try
            {
                var obj = ObjectiveFunction.Value(
                    x =>
                    {
                        for (int i = 0; i < sectors; i++)
                            if (x[i] < optimization?.RxAdjRssiMin || x[i] > optimization?.RxAdjRssiMax) return double.PositiveInfinity;

                        var error = rxNodes
                            .Select((dn, i) => new { err = pos[i] - Distance(x, dn), weight = 1 })
                            .Average(a => a.weight * Math.Pow(a.err, 2));
                        return error;
                    });

                var initialGuess = Vector<double>.Build.Dense(sectors, 0d);

                var solver = new NelderMeadSimplex(1e-7, 50000);
                var result = solver.FindMinimum(obj, initialGuess);
                var rxAdjRssi = result.MinimizingPoint.ToArray();
                //if (rxAdjRssi < optimization?.RxAdjRssiMin) rxAdjRssi = optimization.RxAdjRssiMin;
                //if (rxAdjRssi > optimization?.RxAdjRssiMax) rxAdjRssi = optimization.RxAdjRssiMax;
                or.RxNodes.Add(g.Key.Id, new ProposedValues { RxAdjRssi = rxAdjRssi, Absorption = Enumerable.Repeat(absorption, sectors).ToArray(), Error = result.FunctionInfoAtMinimum.Value });
            }
            catch (Exception ex)
            {
                Log.Error("Error optimizing {0}: {1}\n{2}", g.Key.Id, ex.Message, ex.StackTrace);
            }
        }

        return or;
    }
}
