using Zimo.Core.Numerics;

namespace Zimo.UI.Towing;

/// <summary>Represents the model drawn for a tug.</summary>
/// <param name="Url">
/// The model's url, naming its content by its SHA-256 digest, as imported
/// models are stored.
/// </param>
/// <param name="Center">
/// The model's footprint center in the tug's frame, in meters, the model's +X
/// along the tug's.
/// </param>
/// <param name="Length">The footprint's length along +X, in meters.</param>
/// <param name="Width">The footprint's width, in meters.</param>
internal sealed record TugModel(
    Uri Url,
    Point2d Center,
    double Length,
    double Width);