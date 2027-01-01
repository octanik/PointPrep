using System.ComponentModel;
using System.Globalization;
using System.Text.Json;

namespace PointPrep.App.Localization;

/// <summary>
/// Texts of the user interface in Finnish and English (Strings.*.json). XAML binds to the indexer:
/// {Binding [Key], Source={x:Static loc:Localizer.Instance}}; changing the language updates every binding and the number format.
/// </summary>
public sealed class Localizer : INotifyPropertyChanged
{
    public const string English = "en-US", Finnish = "fi-FI";

    private IReadOnlyDictionary<string, string> _strings = Load(English);
    private string _language = English;

    public static Localizer Instance { get; } = new();
    public event PropertyChangedEventHandler? PropertyChanged;

    public string this[string key] => _strings.TryGetValue(key, out var text) ? ForSystem(text, OperatingSystem.IsMacOS()) : $"[{key}]";

    /// <summary>Shortcuts are written as in Windows; in macOS they have the Command key.</summary>
    public static string ForSystem(string text, bool mac) => mac ? text.Replace("Ctrl+", "⌘") : text;

    public string Format(string key, params object?[] arguments) => string.Format(Culture, this[key], arguments);
    public CultureInfo Culture => CultureInfo.GetCultureInfo(_language);

    public string Language
    {
        get => _language;
        set
        {
            _language = value == Finnish ? Finnish : English;
            _strings = Load(_language);
            CultureInfo.CurrentCulture = CultureInfo.CurrentUICulture = Culture;
            CultureInfo.DefaultThreadCurrentCulture = CultureInfo.DefaultThreadCurrentUICulture = Culture;
            PropertyChanged?.Invoke(this, new(nameof(Language)));
            PropertyChanged?.Invoke(this, new("Item")); // what Avalonia's indexer bindings listen to
        }
    }

    public static string DefaultFor(CultureInfo culture) => culture.TwoLetterISOLanguageName == "fi" ? Finnish : English;

    public static IReadOnlyDictionary<string, string> Load(string language)
    {
        using var stream = typeof(Localizer).Assembly.GetManifestResourceStream($"Strings.{language}.json")!;
        return JsonSerializer.Deserialize<Dictionary<string, string>>(stream)!;
    }
}
