using System.ComponentModel.DataAnnotations;
using Newtonsoft.Json;
using System.Text.Json.Serialization;

namespace ESPresense.Models;

public class DeviceSettings
{
    [JsonPropertyName("id")]
    [JsonProperty("id")]
    [StringLength(64)]
    public string? Id { get; set; }

    [JsonPropertyName("alias")]
    [JsonProperty("alias")]
    [StringLength(64)]
    public string? Alias { get; set; }

    [JsonPropertyName("name")]
    [JsonProperty("name")]
    [StringLength(128)]
    public string? Name { get; set; }

    [JsonPropertyName("rssi@1m")]
    [JsonProperty("rssi@1m")]
    [Range(-127, 128)]
    public int? RefRssi { get; set; }
}
