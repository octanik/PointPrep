using System.Reflection;

namespace PointPrep.Core;

public static class Product
{
    /// <summary>From Directory.Build.props, the only place where the version is changed.</summary>
    public static string Version { get; } = typeof(Product).Assembly.GetCustomAttribute<AssemblyInformationalVersionAttribute>()!.InformationalVersion;
}
