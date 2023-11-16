using System.Text.Json;
using Serilog;

namespace ESPresense.Models;

public class DeviceNode
{
    public Device? Device { get; set; }
    public Node? Node { get; set; }

    public double[] Distances { get; set; }
    public double Rssi { get; set; }

    public DateTime? LastHit { get; set; }
    public int Hits { get; set; }

    public double[] LastDistances { get; set; }

    public bool Current => DateTime.UtcNow - LastHit < TimeSpan.FromSeconds(Node?.Config?.Timeout ?? 30);
    public double RefRssi { get; set; }

    public bool ReadMessage(ArraySegment<byte> payload)
    {
        bool moved = false;

        try
        {
            var reader = new Utf8JsonReader(payload);
            string? prop = null;
            List<double>? nums = null;
            while (reader.Read())
                switch (reader.TokenType)
                {
                    case JsonTokenType.StartObject:
                        break;
                    case JsonTokenType.PropertyName:
                        prop = reader.GetString();
                        break;
                    case JsonTokenType.String:
                        if (prop == "name") NewName(reader.GetString());
                        break;
                    case JsonTokenType.Number:
                        switch (prop)
                        {
                            case "distance":
                                nums.Add(reader.GetDouble());
                                break;
                            case "rssi":
                                Rssi = reader.GetDouble();
                                break;
                            case "rssi@1m":
                                RefRssi = reader.GetDouble();
                                break;
                        }

                        break;
                    case JsonTokenType.StartArray:
                        nums = new List<double>();
                        break;
                    case JsonTokenType.EndArray:
                        moved |= NewDistance(nums!.ToArray());
                        nums = null;
                        break;
                    default:
                        reader.Skip();
                        break;
                }

        }
        catch (Exception ex)
        {
            Log.Warning(ex, "Error reading mqtt message");
        }
        return moved;
    }

    private void NewName(string? name)
    {
        if (Device == null) return;
        if (string.IsNullOrEmpty(name)) return;
        if (Device.Name == name) return;
        Device.Name = name;
        Device.Check = true;
    }

    private bool NewDistance(double[] distances)
    {
        bool moved = false;
        if (LastDistances == null) LastDistances = new double[distances.Length];
        for (int i = 0; i < 8; i++) {
            if (Math.Abs(LastDistances[i] - distances[i]) > 0.25) {
                LastDistance = distance;
                moved = true;
            }
        }
        Distances = nums;
        LastHit = DateTime.UtcNow;
        Hits++;
        return moved;
    }
}
