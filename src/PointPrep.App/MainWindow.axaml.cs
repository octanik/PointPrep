using System.ComponentModel;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Platform.Storage;
using PointPrep.App.Localization;
using PointPrep.Core.Measuring;
using PointPrep.Scanner;
using PointPrep.Viewer;

namespace PointPrep.App;

public partial class MainWindow : Window
{
    public MainWindow()
    {
        InitializeComponent();
        View.CropDragged += (box, finished) => Vm.DragCrop(box, finished);
        View.PointPicked += i => { Vm.Picked(i); ShowPreview(-1); };
        View.PointHovered += ShowPreview;
        Measures.View = Cube.View = Axes.View = Markers.View = View;
        View.InsideChanged += () =>
        {
            InsideButton.IsChecked = View.Inside;
            Ortho.IsEnabled = !View.Inside;
            Vm.ShowInsideHelp(View.Inside);
        };
        ShowGrid.IsChecked = View.ShowGrid = AppSettings.Load().ShowGrid;
        ShowGrid.IsCheckedChanged += (_, _) =>
        {
            View.ShowGrid = ShowGrid.IsChecked == true;
            AppSettings.Update(s => s with { ShowGrid = View.ShowGrid });
        };
        ShowPhoto.IsChecked = View.ShowPhoto = AppSettings.Load().ShowPhoto;
        ShowPhoto.IsCheckedChanged += (_, _) =>
        {
            View.ShowPhoto = ShowPhoto.IsChecked == true;
            AppSettings.Update(s => s with { ShowPhoto = View.ShowPhoto });
        };
        View.PhotoHereChanged += () => ShowPhoto.IsEnabled = View.PhotoHere != null;
        PointSize.ValueChanged += (_, e) => View.PointSize = e.NewValue;
        DragDrop.SetAllowDrop(this, true);
        DragDrop.AddDragOverHandler(this, (_, e) =>
        {
            e.DragEffects = Vm.IsIdle && DroppedFolder(e) != null ? DragDropEffects.Copy : DragDropEffects.None;
            e.Handled = true;
        });
        DragDrop.AddDropHandler(this, async (_, e) =>
        {
            e.Handled = true;
            if (DroppedFolder(e) is { } folder) await OpenFolderAsync(folder);
        });
        // Before the controls: a focused button would take Enter, a number field would take the letters.
        AddHandler(KeyDownEvent, OnShortcut, RoutingStrategies.Tunnel);
        AddHandler(KeyUpEvent, (_, e) => View.WalkKey(e.Key, down: false), RoutingStrategies.Tunnel, handledEventsToo: true);
        Deactivated += (_, _) => View.StopWalking();
        MakeRoomForWindowButtons();
    }

    protected override void OnPropertyChanged(AvaloniaPropertyChangedEventArgs change)
    {
        base.OnPropertyChanged(change);
        if (change.Property == IsExtendedIntoWindowDecorationsProperty || change.Property == WindowStateProperty) MakeRoomForWindowButtons();
    }

    /// <summary>The buttons of the window are drawn over the header: on the left in macOS, elsewhere on the right.</summary>
    private void MakeRoomForWindowButtons()
    {
        if (HeaderTools == null) return; // still being created
        bool shown = IsExtendedIntoWindowDecorations && WindowState != WindowState.FullScreen, mac = OperatingSystem.IsMacOS();
        HeaderActions.Margin = shown && mac ? new(70, 0, 0, 0) : default;
        HeaderTools.Margin = shown && !mac ? new(0, 0, 130, 0) : default;
    }

    private MainViewModel Vm => (MainViewModel)DataContext!;

    protected override void OnDataContextChanged(EventArgs e)
    {
        base.OnDataContextChanged(e);
        if (DataContext is not MainViewModel vm) return;
        vm.PropertyChanged += OnViewModelChanged;
        vm.CloudMoved += change => View.MoveCloud(vm.Cloud!, change);
    }

    private void OnViewModelChanged(object? sender, PropertyChangedEventArgs e)
    {
        // Null also when work starts or ends: the box must not be dragged while the points change.
        if (e.PropertyName is null or nameof(MainViewModel.CropBox) or nameof(MainViewModel.Crop))
        {
            View.Crop = Vm.CropBox;
            View.CropEditable = Vm.IsCropEditing && Vm.IsIdle;
        }
        if (e.PropertyName is null or nameof(MainViewModel.Frame)) (Markers.Places, View.Panoramas) = (Vm.Scanners, Vm.Panoramas);
        if (e.PropertyName is null or nameof(MainViewModel.Pick)) { View.Picking = Vm.Pick != PickMode.None; ShowPreview(-1); }
        // A click belongs to the command that is on, or to the grips of the box.
        Markers.IsVisible = Vm.IsIdle && Vm.Pick == PickMode.None && !Vm.IsCropEditing;
        if (e.PropertyName is null or nameof(MainViewModel.Measurements))
            Measures.Marks = Vm.Measurements.Select(Mark).ToList();
        if (e.PropertyName is null or nameof(MainViewModel.FirstClick)) Measures.Start = Vm.FirstClick;
        if (e.PropertyName == nameof(MainViewModel.SourceIndex)) ReloadPoints();
        if (e.PropertyName == nameof(MainViewModel.ColorModeIndex)) View.SetColors(Vm.Colors());
    }

    private static MeasureMark Mark(Measurement m) => new(m.From, m.To, MainViewModel.MeasureText(m)) { Extension = m.Extension, Normal = m.Normal };

    private int _previewPoint = -1;
    private bool _previewBusy;

    /// <summary>The result under the mouse before the click; in the background and always for the latest point.</summary>
    private async void ShowPreview(int index)
    {
        _previewPoint = index;
        if (index < 0) Measures.Preview = null;
        if (_previewBusy) return;
        _previewBusy = true;
        while (_previewPoint is >= 0 and var i)
        {
            var result = Vm.Preview(i) is { } measure ? await Task.Run(measure) : null;
            if (_previewPoint != i) continue;
            Measures.Preview = result is { } m ? Mark(m) : null;
            break;
        }
        _previewBusy = false;
    }

    private void OnRemoveMeasurement(object? sender, RoutedEventArgs e) { if ((sender as Control)?.DataContext is MeasureRow row) Vm.RemoveMeasurement(row.Number); }
    private void OnClearMeasurements(object? sender, RoutedEventArgs e) => Vm.ClearMeasurements();

    private async void ReloadPoints()
    {
        int source = Vm.SourceIndex;
        AppSettings.Update(s => s with { DensePoints = source == 1, ScannerPoints = source == 2 });
        if (!Vm.NeedsReload || !await Vm.ReloadAsync()) return;
        View.PointSpacing = Vm.Scan!.Project.Spacing;
        View.SetCloud(Vm.Cloud!, Vm.Colors(), keepView: true);
    }

    public async Task OpenFolderAsync(string folder)
    {
        folder = Path.TrimEndingDirectorySeparator(Path.GetFullPath(folder));
        // The user may well point at 'filtered' or 'Station1' inside the project.
        if (!ScanProject.IsProject(folder) && Path.GetDirectoryName(folder) is { } parent && ScanProject.IsProject(parent)) folder = parent;
        if (!await Vm.OpenAsync(folder)) return;
        View.PointSpacing = Vm.Scan!.Project.Spacing;
        View.SetCloud(Vm.Cloud!, Vm.Colors());
        AppSettings.Update(s => s with { ScanFolder = Path.GetDirectoryName(folder) });
    }

    private async void OnOpen(object? sender, RoutedEventArgs e) => await OpenAsync();
    private async void OnExport(object? sender, RoutedEventArgs e) => await ExportAsync();
    private void OnCrop(object? sender, RoutedEventArgs e) => Vm.ToggleCrop();
    private void OnRemoveCrop(object? sender, RoutedEventArgs e) => Vm.RemoveCrop();
    private async void OnStraighten(object? sender, RoutedEventArgs e) => await Vm.StraightenAsync();
    private void OnTurn(object? sender, RoutedEventArgs e) => Vm.TurnQuarter();
    private void OnUndo(object? sender, RoutedEventArgs e) => Vm.Undo();
    private void OnResetFrame(object? sender, RoutedEventArgs e) => Vm.ResetFrame();
    private void OnFit(object? sender, RoutedEventArgs e) => View.Fit();
    private void OnInside(object? sender, RoutedEventArgs e)
    {
        ToggleInside();
        InsideButton.IsChecked = View.Inside; // the click has changed it already
    }

    private void ToggleInside()
    {
        if (View.Leave() || !Vm.CanExport) return;
        View.Enter(Vm.Scanners.MinBy(s => (s.Place - View.Target).Length).Place);
    }

    private void OnOrtho(object? sender, RoutedEventArgs e) => View.Orthographic = Ortho.IsChecked == true;

    private void OnLanguage(object? sender, RoutedEventArgs e)
    {
        var localizer = Localizer.Instance;
        localizer.Language = localizer.Language == Localizer.Finnish ? Localizer.English : Localizer.Finnish;
        AppSettings.Update(s => s with { Language = localizer.Language });
        // A closed combo box keeps the text it showed until something is selected again.
        foreach (var box in (ComboBox[])[SourceBox, ColorBox, LayoutBox])
        {
            int selected = box.SelectedIndex;
            box.SelectedIndex = -1;
            box.SelectedIndex = selected;
        }
    }

    private async Task OpenAsync()
    {
        if (Vm.IsBusy) return;
        var start = AppSettings.Load().ScanFolder is { } last ? await StorageProvider.TryGetFolderFromPathAsync(last) : null;
        var folders = await StorageProvider.OpenFolderPickerAsync(new() { Title = Localizer.Instance["Open.Title"], SuggestedStartLocation = start });
        if (folders is [var folder, ..] && folder.TryGetLocalPath() is { } path) await OpenFolderAsync(path);
    }

    private async Task ExportAsync()
    {
        if (!Vm.CanExport) return;
        // Next to the project folder, not in it: the scanner's folder is left as it is.
        var file = await StorageProvider.SaveFilePickerAsync(new()
        {
            Title = Localizer.Instance["Export.Title"],
            SuggestedFileName = Vm.SuggestedFileName,
            SuggestedStartLocation = Path.GetDirectoryName(Vm.Scan!.Project.Folder) is { } parent ? await StorageProvider.TryGetFolderFromPathAsync(parent) : null,
            DefaultExtension = "e57",
            FileTypeChoices = [new FilePickerFileType(Localizer.Instance["Export.FileType"]) { Patterns = ["*.e57"] }],
        });
        if (file?.TryGetLocalPath() is { } path) await Vm.ExportAsync(path);
    }

    private async void OnShortcut(object? sender, KeyEventArgs e)
    {
        bool typing = FocusManager?.GetFocusedElement() is TextBox;
        // Command in macOS is what Control is elsewhere.
        var modifiers = OperatingSystem.IsMacOS() && e.KeyModifiers == KeyModifiers.Meta ? KeyModifiers.Control : e.KeyModifiers;
        switch (e.Key, modifiers)
        {
            case (Key.O, KeyModifiers.Control): e.Handled = true; await OpenAsync(); break;
            case (Key.E, KeyModifiers.Control): e.Handled = true; await ExportAsync(); break;
            case (Key.Escape, KeyModifiers.None) when Vm.Pick != PickMode.None:
                e.Handled = true;
                if (!Vm.CancelFirstClick()) Vm.Pick = PickMode.None;
                break;
            case (Key.M, KeyModifiers.None) when !typing: e.Handled = true; Vm.IsMeasuring = !Vm.IsMeasuring; break;
            // The delete key of a Mac is Back.
            case (Key.Delete or Key.Back, KeyModifiers.None) when !typing: e.Handled = true; Vm.RemoveLastMeasurement(); break;
            case (Key.Escape, KeyModifiers.None): e.Handled = View.CancelDrag() || View.Leave(); break;
            case (Key.I, KeyModifiers.None) when !typing: e.Handled = true; ToggleInside(); break;
            case (Key.Z, KeyModifiers.Control) when !typing: e.Handled = true; Vm.Undo(); break;
            // Enter in a number field belongs to the field.
            case (Key.Enter, KeyModifiers.None) when !typing && Vm.IsCropEditing: e.Handled = true; Vm.AcceptCrop(); break;
            case (Key.R, KeyModifiers.None) when !typing: e.Handled = true; Vm.ToggleCrop(); break;
            case (Key.F, KeyModifiers.None) when !typing: e.Handled = true; View.Fit(); break;
            case (Key.O, KeyModifiers.None) when !typing: e.Handled = true; if (Ortho.IsEnabled) Ortho.IsChecked = Ortho.IsChecked != true; break;
            case (Key.P, KeyModifiers.None) when !typing: e.Handled = true; if (ShowPhoto.IsEnabled) ShowPhoto.IsChecked = ShowPhoto.IsChecked != true; break;
            // The arrow keys also work lists and sliders.
            case (_, KeyModifiers.None) when !typing && (View.IsFocused || e.Key is not (Key.Up or Key.Down or Key.Left or Key.Right)):
                e.Handled = View.WalkKey(e.Key, down: true);
                break;
        }
    }

    private static string? DroppedFolder(DragEventArgs e) =>
        e.DataTransfer.TryGetFiles()?.OfType<IStorageFolder>().Select(f => f.TryGetLocalPath()).FirstOrDefault(p => p != null);
}
