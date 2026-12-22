using System.Reflection;
using Zimo.Core.Numerics;
using Zimo.Visualization.Primitives;

namespace Zimo.UI.Editing;

/// <summary>
/// A scene object, or a property that its record's constructor sets. Records
/// are rebuilt through that constructor, so that they validate themselves and
/// derive the rest of their state.
/// </summary>
internal sealed class EditableProperty
{
    private const BindingFlags PropertyBindingFlags
        = BindingFlags.Public | BindingFlags.Instance | BindingFlags.IgnoreCase;

    private readonly EditableProperty? _parent;
    private readonly PropertyInfo? _property;
    private readonly ConstructorInfo? _constructor;

    private EditableProperty(
        Type type,
        EditableProperty? parent = null,
        PropertyInfo? property = null)
    {
        _parent = parent;
        _property = property;
        Type = type;

        // A nullable is one value, though its constructor sets its Value.
        if (Nullable.GetUnderlyingType(type) is not null)
            return;

        foreach (var constructor in type.GetConstructors())
        {
            var properties = constructor
                .GetParameters()
                .Select(parameter => type.GetProperty(
                    parameter.Name!,
                    PropertyBindingFlags,
                    null,
                    parameter.ParameterType,
                    [],
                    null))
                .ToArray();
            if (properties.Length == 0 || properties.Contains(null))
                continue;

            _constructor = constructor;
            Properties = [.. properties.Select(property => new EditableProperty(
                property!.PropertyType,
                this,
                property))];
            break;
        }
    }

    public static EditableProperty Primitive { get; } = new(typeof(BoxPrimitive));

    public string Name
        => _property!.Name;

    public Type Type { get; }

    /// <summary>The properties of a record, else none.</summary>
    public IReadOnlyList<EditableProperty> Properties { get; } = [];

    public object Get(object owner)
        => _property!.GetValue(owner)!;

    /// <summary>
    /// <paramref name="primitive"/> with this property set to
    /// <paramref name="value"/>.
    /// </summary>
    public object Set(object primitive, object value)
    {
        if (_parent is null)
            return value;

        var owner = _parent.GetFromPrimitive(primitive);
        return _parent.Set(
            primitive,
            _parent.Construct(
                property => property == this ? value : property.Get(owner)));
    }

    /// <summary>
    /// <paramref name="value"/> changed as <paramref name="before"/> changed
    /// into <paramref name="after"/>, set doubles and ints by as much, poses
    /// rigidly, records property by property, and anything else into
    /// <paramref name="after"/>.
    /// </summary>
    public object Shift(object value, object before, object after)
        => Equals(before, after) ? value : after switch
        {
            double afterDouble
                when value is double valueDouble && before is double beforeDouble
                => valueDouble + (afterDouble - beforeDouble),
            int afterInt => (int)value + (afterInt - (int)before),
            Pose2d afterPose => ((Pose2d)value).MoveWith((Pose2d)before, afterPose),
            _ when _constructor is null => after,
            _ => Construct(property => property.Shift(
                property.Get(value),
                property.Get(before),
                property.Get(after)))
        };

    // This property's value in the primitive at the root of the tree.
    private object GetFromPrimitive(object primitive)
        => _parent is null ? primitive : Get(_parent.GetFromPrimitive(primitive));

    // A new record of this property's type, its properties given by
    // getPropertyValue.
    private object Construct(Func<EditableProperty, object> getPropertyValue)
        => _constructor!.Invoke(
            BindingFlags.DoNotWrapExceptions,
            null,
            [.. Properties.Select(getPropertyValue)],
            null)!;
}