using System.Reflection;
using Zimo.Core.Numerics;
using Zimo.Visualization.Primitives;

namespace Zimo.UI.Editing;

/// <summary>
/// A scene object, or a property that its record's constructor sets. Records
/// are rebuilt through that constructor, so that they validate themselves and
/// derive the rest of their state.
/// </summary>
internal sealed class Field
{
    private const BindingFlags Properties
        = BindingFlags.Public | BindingFlags.Instance | BindingFlags.IgnoreCase;

    private readonly Field? _parent;
    private readonly PropertyInfo? _property;
    private readonly ConstructorInfo? _constructor;

    private Field(Type type, Field? parent = null, PropertyInfo? property = null)
    {
        _parent = parent;
        _property = property;
        Type = type;

        foreach (var constructor in type.GetConstructors())
        {
            var properties = constructor
                .GetParameters()
                .Select(parameter => type.GetProperty(
                    parameter.Name!,
                    Properties,
                    null,
                    parameter.ParameterType,
                    [],
                    null))
                .ToArray();
            if (properties.Length == 0 || properties.Contains(null))
                continue;

            _constructor = constructor;
            Fields = [.. properties.Select(
                property => new Field(property!.PropertyType, this, property))];
            break;
        }
    }

    public static Field Primitive { get; } = new(typeof(BoxPrimitive));

    public string Name
        => _property!.Name;

    public Type Type { get; }

    /// <summary>The fields of a record, else none.</summary>
    public IReadOnlyList<Field> Fields { get; } = [];

    public object Get(object owner)
        => _property!.GetValue(owner)!;

    /// <summary>
    /// <paramref name="primitive"/> with this field set to
    /// <paramref name="value"/>.
    /// </summary>
    public object Set(object primitive, object value)
    {
        if (_parent is null)
            return value;

        var owner = _parent.Of(primitive);
        return _parent.Set(
            primitive,
            _parent.Construct(field => field == this ? value : field.Get(owner)));
    }

    /// <summary>
    /// <paramref name="value"/> changed as <paramref name="before"/> changed
    /// into <paramref name="after"/>: doubles and ints by as much, poses
    /// rigidly, records field by field, and anything else into
    /// <paramref name="after"/>.
    /// </summary>
    public object Shift(object value, object before, object after)
        => Equals(before, after) ? value : after switch
        {
            double x => (double)value + (x - (double)before),
            int n => (int)value + (n - (int)before),
            Pose2d pose => Move((Pose2d)value, (Pose2d)before, pose),
            _ when _constructor is null => after,
            _ => Construct(field => field.Shift(
                field.Get(value), field.Get(before), field.Get(after)))
        };

    // Where pose was relative to before, now relative to after.
    private static Pose2d Move(Pose2d pose, Pose2d before, Pose2d after)
    {
        var (x, y) = after.TransformPoint(
            before.TransformPointInverse(new(pose.X, pose.Y)));
        return new(x, y, pose.Theta + (after.Theta - before.Theta));
    }

    private object Of(object primitive)
        => _parent is null ? primitive : Get(_parent.Of(primitive));

    private object Construct(Func<Field, object> value)
        => _constructor!.Invoke(
            BindingFlags.DoNotWrapExceptions,
            null,
            [.. Fields.Select(value)],
            null)!;
}