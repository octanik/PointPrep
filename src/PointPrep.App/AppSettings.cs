using System.Text.Json;

namespace PointPrep.App;

/// <summary>User settings in the application data folder. A broken or locked file means defaults, never an error.</summary>
public sealed record AppSettings(string? Language = null, string? ScanFolder = null, bool ScannerPoints = false, bool DensePoints = false,
                                 bool ShowGrid = true, bool ShowPhoto = true)
{
    private static readonly string FilePath = Path.Combine(
        Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData), "PointPrep", "settings.json");

    public static AppSettings Load()
    {
        try { return JsonSerializer.Deserialize<AppSettings>(File.ReadAllText(FilePath)) ?? new(); }
        catch (Exception e) when (e is IOException or JsonException or UnauthorizedAccessException) { return new(); }
    }

    public static void Update(Func<AppSettings, AppSettings> change)
    {
        try
        {
            Directory.CreateDirectory(Path.GetDirectoryName(FilePath)!);
            File.WriteAllText(FilePath, JsonSerializer.Serialize(change(Load())));
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException) { }
    }
}
