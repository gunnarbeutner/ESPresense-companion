using System.Collections.Concurrent;
using System.Text.Json.Serialization;
using ESPresense.Converters;
using ESPresense.Extensions;
using MathNet.Spatial.Euclidean;
using MathNet.Spatial.Units;
using SQLite;
using ESPresense.Utils;

namespace ESPresense.Models;

public class Node
{
    public Node(string? id)
    {
        Id = id;
    }

    [JsonIgnore]
    public Config? Config { get; private set; }

    [PrimaryKey]
    public string? Id { get; private set; }
    public string? Name { get; private set; }

    public double? X { get; private set; }
    public double? Y { get; private set; }
    public double? Z { get; private set; }
    public bool HasLocation => X.HasValue && Y.HasValue && Z.HasValue;
    public bool Stationary { get; private set; }

    public double MaxDistance { get; private set; }

    [Ignore][JsonConverter(typeof(Point3DConverter))]
    public Point3D Location
    {
        get => new(X ?? 0, Y ?? 0, Z ?? 0);
        private set
        {
            X = value.X;
            Y = value.Y;
            Z = value.Z;
        }
    }


    public void Update(Config c, ConfigNode cn, IEnumerable<Floor> floors)
    {
        Config = c;
        Name = cn.Name;
        Floors = floors.ToArray();
        double[]? point = cn.Point?.EnsureLength(3);
        Location = new Point3D(point?[0] ?? 0, point?[1] ?? 0, point?[2] ?? 0);
        Stationary = cn.Stationary;
        MaxDistance = cn?.MaxDistance ?? 25;
    }

    public double[]? SectorRxAdjRssi { get; set; }
    public double[]? SectorAbsorption { get; set; }

    public double SectorRxAdjRssiForPoint(Point2D point)
    {
        if (SectorRxAdjRssi == null) return 0;
        var angle = new Vector2D(1, 0).SignedAngleTo(Location.ToPoint2D().VectorTo(point));
        var sector = (int)Math.Floor(angle.Degrees * SectorRxAdjRssi.Length / 360d);
        //Console.WriteLine("rx: {0}, tx: {1}, angle: {2}, sector: {3}, rxAdjRssi: {4}", Location.ToPoint2D(), point, angle.Degrees, sector, SectorRxAdjRssi[sector]);
        return SectorRxAdjRssi[sector];
    }

    public double SectorAbsorptionForPoint(Point2D point)
    {
        if (SectorAbsorption == null) return 3.5;
        var angle = new Vector2D(1, 0).SignedAngleTo(Location.ToPoint2D().VectorTo(point));
        var sector = (int)Math.Floor(angle.Degrees * SectorAbsorption.Length / 360d);
        return SectorAbsorption[sector];
    }

    public Floor[]? Floors { get; private set; }

    public ConcurrentDictionary<string, RxNode> RxNodes { get; } = new(comparer: StringComparer.OrdinalIgnoreCase);

    public override string ToString()
    {
        return $"{nameof(Id)}: {Id}";
    }
}

public class Floor
{
    [JsonIgnore]
    public Config? Config { get; private set; }

    public string? Id { get;private  set; }
    public string? Name { get; private set; }
    public Point3D[]? Bounds { get; private set; }

    public ConcurrentDictionary<string, Room> Rooms { get; } = new(StringComparer.OrdinalIgnoreCase);
    public ConcurrentDictionary<string, Absorber> Absorbers { get; } = new(StringComparer.OrdinalIgnoreCase);

    public void Update(Config c, ConfigFloor cf)
    {
        Config = c;
        Name = cf.Name;
        Id = cf.GetId();
        Bounds = cf.Bounds?.Select(b => new Point3D(b[0], b[1], b[2])).ToArray();

        foreach (var room in cf.Rooms ?? Enumerable.Empty<ConfigRoom>()) Rooms.GetOrAdd(room.GetId(), a => new Room()).Update(c, this, room);
        foreach (var absorber in cf.Absorbers ?? Enumerable.Empty<ConfigAbsorber>()) Absorbers.GetOrAdd(absorber.GetId(), a => new Absorber()).Update(c, this, absorber);
    }


    public override string ToString()
    {
        return $"{nameof(Id)}: {Id}";
    }

    public bool Contained(double? z)
    {
        if (z == null) return false;
        if (Bounds == null) return false;
        return z >= Bounds[0].Z && z <= Bounds[1].Z;
    }

    record class EdgeInfo(object Object, double Factor, LineSegment2D Edge)
    {
        public bool Visited { get; private set; } = false;

        public void Visit()
        {
            Visited = true;
        }
    }

    readonly record struct HitInfo(object Object, double Factor);

	public double DistanceWithAbsorbers(Point3D start, Point3D end)
	{
        //Console.WriteLine("------------");
        //Console.WriteLine("Trace from {0} to {1}", start, end);
        //Console.WriteLine("Plain distance: {0}", start.DistanceTo(end));

		var stepSize = 0.01;
		var epsilon = start.VectorTo(end).Normalize().ScaleBy(stepSize);

        var edgesAbsorbers = Absorbers.Values.SelectMany(a => a.Polygon?.Edges, (a, e) => new EdgeInfo(a, a.Factor ?? Config.WallAbsorberFactor, e));
        var edgesRooms = Rooms.Values.SelectMany(a => a.Polygon?.Edges, (a, e) => new EdgeInfo(a, 1.0d, e));
        var edges = edgesAbsorbers.Concat(edgesRooms).ToArray();

        var stack = new Stack<HitInfo>();

        var room = Rooms.Values.Where(a => a.Polygon?.EnclosesPoint(start.ToPoint2D()) ?? false).FirstOrDefault();
        if (room != null)
        {
            //Console.WriteLine("starting in room {0}", room);
            stack.Push(new HitInfo(room, 1.0d));
        }

        var absorber = Absorbers.Values.Where(a => a.Polygon?.EnclosesPoint(start.ToPoint2D()) ?? false).FirstOrDefault();
        if (absorber != null)
        {
            //Console.WriteLine("starting in absorber {0}", absorber);
            stack.Push(new HitInfo(absorber, absorber.Factor ?? Config.WallAbsorberFactor));
        }

        Point2D? LineIntersection(LineSegment2D line, LineSegment2D other) => line.TryIntersect(other, out var intersection, Angle.FromRadians(0.001)) ? intersection : null;
        Point3D MakePoint3D(Point2D point, int Z) => new Point3D(point.X, point.Y, Z);

		double distance = 0;
		var current = start;
		bool last = false;
		do
		{
            var line2d = new LineSegment2D((current).ToPoint2D(), end.ToPoint2D());
            var line3d = new LineSegment3D(current, end);
            var hits = edges
                .Where(e => !e.Visited)
                .Select(e => new { info = e, intersection = LineIntersection(line2d, e.Edge) })
                .Where(h => h.intersection.HasValue)
                .OrderBy(h => current.ToPoint2D().DistanceTo(h.intersection.Value))
                .Select(h => new {
                    info = h.info,
                    intersection = Plane.FromPoints(
                        MakePoint3D(h.info.Edge.StartPoint, 0),
                        MakePoint3D(h.info.Edge.EndPoint, 0),
                        MakePoint3D(h.intersection.Value, 1)
                    ).IntersectionWith(line3d)
                })
                .Take(1)
                .ToArray();
			Point3D next;
            double factor;
            if (!hits.Any())
            {
                //Console.WriteLine("{0} -> {1}, no hit", current, end);
                next = end;
                last = true;
                if (stack.TryPeek(out var hitInfo))
                {
                    //Console.WriteLine("was previously in: {0}", hitInfo);
                    factor = hitInfo.Factor;
                }
                else
                    factor = Config.WallAbsorberFactor;
            }
            else
            {
                var hit = hits.First();
                //Console.WriteLine("{0} -> {1}, hit: {2}", current, end, hit);
                hit.info.Visit();
                next = hit.intersection.Value;
                bool entered = true;
                if (stack.TryPeek(out var hitInfo))
                {
                    if (hitInfo.Object == hit.info.Object)
                    {
                        entered = false;
                        stack.Pop();
                    }
                    factor = hitInfo.Factor;
                    //Console.WriteLine("left: {0}", hitInfo);
                }
                else
                    factor = Config.WallAbsorberFactor;
                if (entered)
                {
                    //Console.WriteLine("entered {0}", hit.info.Object);
                    stack.Push(new HitInfo(hit.info.Object, hit.info.Factor));
                }
            }
            //Console.WriteLine("current: {0}, next: {1}", current, next);
			distance += (factor - 1.0d) * current.DistanceTo(next);
			current = next;
		} while (!last && current != end);
        //Console.WriteLine("Distance adjustment: {0}", distance);
        //Console.WriteLine("Distance: {0}", distance + start.DistanceTo(end));
        //Console.WriteLine("^^^^^^^^");
		return distance + start.DistanceTo(end);
	}
}

public class Room
{
    [JsonIgnore]
    public Config? Config { get; private set; }

    public string? Id { get;private  set; }
    public string? Name { get; private set; }

    [JsonIgnore]
    public Polygon2D? Polygon { get; private set; }

    public Floor? Floor { get; set; }

    public void Update(Config config, Floor floor, ConfigRoom room)
    {
        Config = config;
        Floor = floor;
        Name = room.Name;
        Id = room.GetId();
        Polygon = new Polygon2D(room.Points?.Select(a => new Point2D(a[0], a[1])) ?? Enumerable.Empty<Point2D>());
    }

    public override string ToString()
    {
        return $"{nameof(Id)}: {Id}";
    }
}

public class Absorber
{
    [JsonIgnore]
    public Config? Config { get; private set; }

    public string? Id { get;private  set; }
    public string? Name { get; private set; }

    [JsonIgnore]
    public Polygon2D? Polygon { get; private set; }

    public double? Factor { get; private set; }

    public Floor? Floor { get; set; }

    public void Update(Config config, Floor floor, ConfigAbsorber absorber)
    {
        Config = config;
        Floor = floor;
        Name = absorber.Name;
        Id = absorber.GetId();
        Polygon = new Polygon2D(absorber.Points?.Select(a => new Point2D(a[0], a[1])) ?? Enumerable.Empty<Point2D>());
        Factor = absorber.Factor;
    }

    public override string ToString()
    {
        return $"{nameof(Id)}: {Id}";
    }
}
