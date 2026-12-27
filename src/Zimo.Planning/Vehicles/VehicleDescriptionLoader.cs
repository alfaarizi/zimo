using System.Globalization;
using System.Xml;
using YamlDotNet.Core;
using YamlDotNet.Core.Events;
using Zimo.Core.Geometry;
using Zimo.Planning.CollisionDetection;

namespace Zimo.Planning.Vehicles;

/// <summary>
/// Loads vehicle descriptions from <c>vehicle_info.param.yaml</c>
/// and <c>vehicle.urdf</c>.
/// </summary>
/// <remarks>Based on Autoware's vehicle description packages.</remarks>
public static class VehicleDescriptionLoader
{
    /// <summary>
    /// Loads a tug's geometry, kinematic limits, and visual model.
    /// </summary>
    /// <param name="vehicleInfoYaml">
    /// The YAML text defining the tug's motion model and parameters.
    /// </param>
    /// <param name="urdf">
    /// The URDF text defining the visual mesh, hitch cylinder, and optional
    /// towbar geometry.
    /// </param>
    public static VehicleDescription<TugInfo> LoadTugDescription(
        string vehicleInfoYaml,
        string urdf)
    {
        var parametersByName = ReadParameters(vehicleInfoYaml);
        return CreateDescription(
            new TugInfo(
                Enum.Parse<MotionModel>(parametersByName["motion_model"]),
                ParseDouble(parametersByName["hitch_offset"]),
                ParseOptional("wheel_base") ?? 0,
                ParseOptional("max_steer_angle") ?? 0,
                ParseOptional("max_towbar_angle"),
                ParseOptional("towbar_length")),
            urdf) with
        {
            Hitch = ReadCollisionCylinder(urdf),
            Towbar = ReadTowbar(urdf)
        };

        double? ParseOptional(string name)
            => parametersByName.TryGetValue(name, out var text)
                ? ParseDouble(text)
                : null;
    }

    /// <summary>
    /// Loads an aircraft's geometry, towing limit, and visual model.
    /// </summary>
    /// <param name="vehicleInfoYaml">
    /// The YAML text defining the wheelbase and towing angle limit.
    /// </param>
    /// <param name="urdf">
    /// The URDF text defining the visual mesh and towed gear cylinder.
    /// </param>
    /// <exception cref="FormatException">
    /// The URDF does not specify a collision cylinder for the towed gear.
    /// </exception>
    public static VehicleDescription<AircraftInfo> LoadAircraftDescription(
        string vehicleInfoYaml,
        string urdf)
    {
        var parametersByName = ReadParameters(vehicleInfoYaml);
        return CreateDescription(
            new AircraftInfo(
                ParseDouble(parametersByName["wheel_base"]),
                ParseDouble(parametersByName["max_towing_angle"])),
            urdf) with
        {
            TowedGear = ReadCollisionCylinder(urdf)
                ?? throw new FormatException(
                    "The URDF needs a collision cylinder for the towed gear.")
        };
    }

    // Read scalar key-value pairs and skip keys that introduce nested mappings.
    private static Dictionary<string, string> ReadParameters(string vehicleInfoYaml)
    {
        Dictionary<string, string> parametersByName = new(StringComparer.Ordinal);
        var parser = new Parser(new StringReader(vehicleInfoYaml));
        while (parser.MoveNext())
            if (parser.Current is Scalar name
                && parser.MoveNext()
                && parser.Current is Scalar value)
                parametersByName.Add(name.Value, value.Value);
        return parametersByName;
    }

    // Read the visual mesh and project its origin onto the XY plane.
    private static VehicleDescription<TInfo> CreateDescription<TInfo>(
        TInfo info,
        string urdf)
    {
        using var reader = XmlReader.Create(new StringReader(urdf));
        reader.ReadToFollowing("origin");
        var position = ReadVector(reader, "xyz");
        var rotation = ReadVector(reader, "rpy");
        reader.ReadToFollowing("mesh");
        return new(
            info,
            reader.GetAttribute("filename")
                ?? throw new FormatException(
                    "The URDF needs a visual origin and mesh."),
            new(position[0], position[1], rotation[2]));
    }

    // Read the hitch or towed gear cylinder and apply the joint offset
    // to express it in the base link frame.
    private static Cylinder3d? ReadCollisionCylinder(string urdf)
    {
        using var reader = XmlReader.Create(new StringReader(urdf));
        reader.ReadToFollowing("collision");
        reader.ReadToFollowing("origin");
        var centerZ = ReadVector(reader, "xyz")[2];
        if (!reader.ReadToFollowing("cylinder"))
            return null;

        var radius = ParseDouble(reader.GetAttribute("radius")!);
        var halfLength = ParseDouble(reader.GetAttribute("length")!) / 2;
        reader.ReadToFollowing("joint");
        reader.ReadToFollowing("origin");
        var position = ReadVector(reader, "xyz");
        centerZ += position[2];
        return new(
            new(new(position[0], position[1]), radius),
            centerZ - halfLength,
            centerZ + halfLength);
    }

    // Read the towbar link's boxes and group those that touch the hitch and the
    // towed gear.
    private static CollisionObject? ReadTowbar(string urdf)
    {
        using var reader = XmlReader.Create(new StringReader(urdf));
        reader.ReadToFollowing("robot");
        var tugName = reader.GetAttribute("name");
        while (reader.GetAttribute("name") != "towbar")
            if (!reader.ReadToFollowing("link"))
                return null;

        using var link = reader.ReadSubtree();
        List<ConvexPrism3d> prisms = [];
        HashSet<int> couplingPrismIndices = [];
        while (link.ReadToFollowing("collision"))
        {
            if (link.GetAttribute("name") is "eye" or "shank" or "head")
                couplingPrismIndices.Add(prisms.Count);
            link.ReadToFollowing("origin");
            var center = ReadVector(link, "xyz");
            link.ReadToFollowing("box");
            var size = ReadVector(link, "size");
            var (minX, maxX) = (center[0] - size[0] / 2, center[0] + size[0] / 2);
            var (minY, maxY) = (center[1] - size[1] / 2, center[1] + size[1] / 2);
            prisms.Add(new(
                new(
                [
                    new(minX, minY),
                    new(maxX, minY),
                    new(maxX, maxY),
                    new(minX, maxY)
                ]),
                center[2] - size[2] / 2,
                center[2] + size[2] / 2));
        }
        return new(
            $"{tugName}/towbar",
            new([.. prisms]),
            default,
            CollisionGroupPrismIndices: couplingPrismIndices);
    }

    // URDF defaults omitted position and rotation vectors to zero.
    private static double[] ReadVector(XmlReader reader, string name)
        => reader.GetAttribute(name) is { } text
            ? [.. text.Split(' ').Select(ParseDouble)]
            : [0, 0, 0];

    private static double ParseDouble(string text)
        => double.Parse(text, CultureInfo.InvariantCulture);
}