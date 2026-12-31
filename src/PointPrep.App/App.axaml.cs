using System.Globalization;
using Avalonia;
using Avalonia.Controls.ApplicationLifetimes;
using Avalonia.Markup.Xaml;
using PointPrep.App.Localization;

namespace PointPrep.App;

public partial class App : Application
{
    public override void Initialize() => AvaloniaXamlLoader.Load(this);

    public override void OnFrameworkInitializationCompleted()
    {
        var settings = AppSettings.Load();
        Localizer.Instance.Language = settings.Language ?? Localizer.DefaultFor(CultureInfo.CurrentUICulture);
        if (ApplicationLifetime is IClassicDesktopStyleApplicationLifetime desktop)
        {
            var window = new MainWindow { DataContext = new MainViewModel { SourceIndex = settings.ScannerPoints ? 2 : settings.DensePoints ? 1 : 0 } };
            desktop.MainWindow = window;
            // PointPrep.exe <project folder>
            if (desktop.Args is [var folder, ..]) window.Opened += async (_, _) => await window.OpenFolderAsync(folder);
        }
        base.OnFrameworkInitializationCompleted();
    }
}
