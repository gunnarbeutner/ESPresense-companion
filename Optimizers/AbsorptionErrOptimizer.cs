using ESPresense.Extensions;
using ESPresense.Models;
using MathNet.Numerics.LinearAlgebra;
using MathNet.Numerics.Optimization;
using MathNet.Spatial.Euclidean;
using Serilog;

namespace ESPresense.Optimizers;

public class AbsorptionErrOptimizer : IOptimizer
{
    private readonly State _state;

    public AbsorptionErrOptimizer(State state)
    {
        _state = state;
    }

    public string Name => "Absorption NelderMead";

    public OptimizationResults Optimize(OptimizationSnapshot os)
    {
        var results = new OptimizationResults();

        const int sectors = 4;

        foreach (var g in os.ByRx())
        {
            var rxNodes = g.Where(b => b.Current && b.Distance < b.Rx.MaxDistance).ToArray();
            var pos = rxNodes.Select(n => n.Rx.Location.DistanceTo(n.Tx.Location)).ToArray();
            _state.Nodes.TryGetValue(g.Key.Id, out var rxn);

            double Distance(Vector<double> x, Measure dn) {
                var angle = new Vector2D(1, 0).SignedAngleTo(g.Key.Location.ToPoint2D().VectorTo(dn.Tx.Location.ToPoint2D()));
                //Console.WriteLine("rx: {0}/{1}, tx: {2}, angle: {3}, sector: {4}, x: {5}, rxloc: {6}, txloc: {7}", g.Key.Id, dn.Rx.Id, dn.Tx.Name, angle.Degrees, sector, x, g.Key.Location.ToPoint2D(), dn.Tx.Location.ToPoint2D());
                var rsector = (int)Math.Floor(angle.Degrees * (rxn.SectorRxAdjRssi?.Length ?? 1) / 360d);
                var sectorRxAdjRssi = rxn.SectorRxAdjRssi?[rsector] ?? 0;
                var psector = (int)Math.Floor(angle.Degrees * sectors / 360d);
                //Console.WriteLine("refRssi: {0}, rssi: {1}, sectorRxAdjRssi: {2}, absorption: {3}", dn.RefRssi, dn.Rssi, sectorRxAdjRssi, x[psector]);
                return Math.Pow(10, (dn.RefRssi - dn.Rssi + sectorRxAdjRssi) / (10.0d * x[psector]));
            }

            if (rxNodes.Length < 3) continue;
            var optimization = _state.Config?.Optimization;

            try
            {
                var obj = ObjectiveFunction.Value(
                    x =>
                    {
                        for (int i = 0; i < sectors; i++)
                            if (x[i] <= optimization?.AbsorptionMin || x[i] >= optimization?.AbsorptionMax) return double.PositiveInfinity;

                        var error = rxNodes
                            .Select((dn, i) => new { err = pos[i] - Distance(x, dn), weight = 1 })
                            .Average(a => a.weight * Math.Pow(a.err, 2));
                        //Console.WriteLine("{0,-20}> Absorption: {1:#0.000, 10} Err: {2:##0.0000000000000000}", node.Id, x[0], error);
                        return error;
                    });

                var initialGuess = Vector<double>.Build.Dense(sectors, (optimization?.AbsorptionMax - optimization?.AbsorptionMin) / 2 + optimization?.AbsorptionMin ?? 3d);

                var solver = new NelderMeadSimplex(1e-7, 50000);
                var result = solver.FindMinimum(obj, initialGuess);

                var absorption = result.MinimizingPoint.ToArray();
                //if (absorption < optimization?.AbsorptionMin) continue;
                //if (absorption > optimization?.AbsorptionMax) continue;
                Console.WriteLine("rx: {0}, absorption: {1}", g.Key.Id, string.Join(", ", absorption));
                results.RxNodes.Add(g.Key.Id, new ProposedValues { RxAdjRssi = null, Absorption = absorption, Error = result.FunctionInfoAtMinimum.Value });
            }
            catch (Exception ex)
            {
                Log.Error("Error optimizing {0}: {1}\n{2}", g.Key.Id, ex.Message, ex.StackTrace);
            }
        }

        return results;
    }
}
