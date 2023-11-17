using ESPresense.Extensions;
using ESPresense.Services;
using MathNet.Spatial.Euclidean;

namespace ESPresense.Models;

public class OptimizationResults
{

    public Dictionary<string, ProposedValues> RxNodes { get; set; } = new();

    public double Evaluate(State state, List<OptimizationSnapshot> oss, NodeSettingsStore nss)
    {
        double squaredErrorSum = 0;
        int count = 0;

        foreach (var os in oss)
        {
            foreach (var m in os.Measures)
            {
                var tx = nss.Get(m.Tx.Id);
                var rx = nss.Get(m.Rx.Id);

                state.Nodes.TryGetValue(m.Rx.Id, out var rxn);

                RxNodes.TryGetValue(m.Rx.Id, out var pv);
                double[] rxAdjRssi = pv?.RxAdjRssi ?? rxn.SectorRxAdjRssi ?? new double[] { 0d };
                double txPower = tx.TxRefRssi ?? -59;
                double[] pathLossExponent = pv?.Absorption ?? rxn.SectorAbsorption ?? new double[] { 3 };
                var angle = new Vector2D(1, 0).SignedAngleTo(m.Rx.Location.ToPoint2D().VectorTo(m.Tx.Location.ToPoint2D()));
                var rsector = (int)Math.Floor(angle.Degrees * rxAdjRssi.Length / 360d);
                var psector = (int)Math.Floor(angle.Degrees * pathLossExponent.Length / 360d);
                //double predictedRssi = txPower + rxAdjRssi[sector] - 10 * pathLossExponent[sector] * Math.Log10(distance);
                double predictedDistance = Math.Pow(10, (txPower - m.Rssi + rxAdjRssi[rsector]) / (10.0d * pathLossExponent[psector]));

                var distance = m.Tx.Location.DistanceTo(m.Rx.Location);
                squaredErrorSum += Math.Pow(predictedDistance - distance, 2);
                count++;
            }
        }

        return count > 0 ? Math.Sqrt(squaredErrorSum / count) : double.MaxValue;
    }

}
