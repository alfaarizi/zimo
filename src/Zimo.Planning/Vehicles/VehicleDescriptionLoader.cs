using System.Globalization;
using System.Xml;
using YamlDotNet.Core;
using YamlDotNet.Core.Events;
using Zimo.Core.Geometry;

namespace Zimo.Planning.Vehicles;

/// <summary>
/// Loads vehicle descriptions from the text of a package's
/// <c>vehicle_info.param.yaml</c> and <c>vehicle.urdf</c>.
/// </summary>
/// <remarks>Based on Autoware's vehicle description packages.</remarks>
public static class VehicleDescriptionLoader
{
    /// <summary>Loads a tug's description.</summary>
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
            urdf);

        double? ParseOptional(string name)
            => parametersByName.TryGetValue(name, out var text)
                ? ParseDouble(text)
                : null;
    }

    /// <summary>Loads an aircraft's description.</summary>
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
            TowedGear = ReadTowedGear()
        };

        // Reads the collision cylinder of the towed gear's link and the joint that
        // places the link in the base link.
        Cylinder3d ReadTowedGear()
        {
            using var reader = XmlReader.Create(new StringReader(urdf));
            reader.ReadToFollowing("collision");
            reader.ReadToFollowing("origin");
            var centerZ = ReadVector(reader, "xyz")[2];
            reader.ReadToFollowing("cylinder");
            var radius = ReadDimension("radius");
            var halfLength = ReadDimension("length") / 2;
            reader.ReadToFollowing("joint");
            reader.ReadToFollowing("origin");
            var position = ReadVector(reader, "xyz");
            centerZ += position[2];
            return new(
                new(new(position[0], position[1]), radius),
                centerZ - halfLength,
                centerZ + halfLength);

            double ReadDimension(string name)
                => ParseDouble(reader.GetAttribute(name)
                    ?? throw new FormatException(
                        "The URDF needs a collision cylinder for the towed gear."));
        }
    }

    // Pairs each scalar with the scalar after it. One before a mapping names a
    // level, not a parameter.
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

    // Reads the URDF's visual mesh and its origin, seen from above.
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

    // URDF defaults omitted position and rotation vectors to zero.
    private static double[] ReadVector(XmlReader reader, string name)
        => reader.GetAttribute(name) is { } text
            ? [.. text.Split(' ').Select(ParseDouble)]
            : [0, 0, 0];

    private static double ParseDouble(string text)
        => double.Parse(text, CultureInfo.InvariantCulture);
}