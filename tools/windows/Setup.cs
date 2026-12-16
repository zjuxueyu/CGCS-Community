// Build both executables with tools/package_windows.py. No elevated privileges.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Reflection;
using System.Security.Cryptography;
using System.Windows.Forms;
using Microsoft.Win32;
[assembly: AssemblyTitle("CGCS Community")]
[assembly: AssemblyVersion("@VERSION@.0")]
class Setup {
    const string Version = "@VERSION@";
    const string Title = "CGCS Community " + Version;
    const string Key = @"Software\Microsoft\Windows\CurrentVersion\Uninstall\CGCS-Community-" + Version;
    static readonly string Parent = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "CGCS-Community");
    static readonly string Folder = Path.Combine(Parent, Version);
    static readonly string Remover = Path.Combine(Parent,"Remove-"+Version+"-@PAYLOAD_ID@.exe");
    static readonly Dictionary<string,string> List = new Dictionary<string,string>(StringComparer.OrdinalIgnoreCase);
    static Stream Resource(string name) { return Assembly.GetExecutingAssembly().GetManifestResourceStream(name); }
    static string Hash(string file) {
        using (var f = File.OpenRead(file))
        using (var h = SHA256.Create()) return BitConverter.ToString(h.ComputeHash(f)).Replace("-","").ToLowerInvariant();
    }
    static void CheckPath(string path) {
        for (var d = new DirectoryInfo(path); d != null; d = d.Parent)
            if (d.Exists && (d.Attributes & FileAttributes.ReparsePoint) != 0) throw new IOException("Linked path: " + d.FullName);
    }
    static string Safe(string folder, string name) {
        if (!List.ContainsKey(name) || name.Contains(":") || name.Contains("\\") || name.Split('/').Any(x=>x == "" || x == "." || x == ".."))
            throw new InvalidDataException(name);
        string file = Path.GetFullPath(Path.Combine(folder, name));
        if (!file.StartsWith(folder+"\\",StringComparison.OrdinalIgnoreCase)) throw new InvalidDataException(name);
        CheckPath(Path.GetDirectoryName(file));
        if (File.Exists(file) && (File.GetAttributes(file) & FileAttributes.ReparsePoint) != 0) throw new InvalidDataException(file);
        return file;
    }
    static void RemoveFiles(string folder) {
        var dirs = new HashSet<string>();
        CheckPath(folder);
        foreach (var item in List) {
            string f = Safe(folder,item.Key);
            if (File.Exists(f) && Hash(f) == item.Value) File.Delete(f);
            for (var dir = Path.GetDirectoryName(f); dir != folder; dir = Path.GetDirectoryName(dir)) dirs.Add(dir);
        }
        dirs.Add(folder);
        foreach (var dir in dirs.OrderByDescending(x=>x.Length))
            if (Directory.Exists(dir) && !Directory.EnumerateFileSystemEntries(dir).Any()) Directory.Delete(dir,false);
    }
    static void Links(bool install) {
        dynamic shell = Activator.CreateInstance(Type.GetTypeFromProgID("WScript.Shell"));
        foreach (var place in new [] {Environment.SpecialFolder.Programs,Environment.SpecialFolder.DesktopDirectory}) {
            var dir = Environment.GetFolderPath(place);
            if (String.IsNullOrEmpty(dir) || !Directory.Exists(dir)) continue;
            string lnk = Path.Combine(dir,Title+".lnk"), exe = Path.Combine(Folder,"cgcs.exe");
            dynamic link = shell.CreateShortcut(lnk);
            if (File.Exists(lnk) && !String.Equals((string)link.TargetPath,exe,StringComparison.OrdinalIgnoreCase)) continue;
            if (!install) { if (File.Exists(lnk)) File.Delete(lnk); continue; }
            link.TargetPath = exe;
            link.WorkingDirectory = Folder;
            link.IconLocation = exe+",0";
            link.Save();
        }
    }
#if !REMOVE
    static void Extract(string target) {
        if (Directory.Exists(target)) throw new IOException("该目录已存在，请先卸载同版本或移走原有文件。\nFolder exists. Please uninstall this version first.\n"+target);
        CheckPath(target);
        Directory.CreateDirectory(target);
        var seen = new HashSet<string>();
        using (var zip = new ZipArchive(Resource("payload"),ZipArchiveMode.Read)) {
            foreach (var entry in zip.Entries) {
                if (!entry.FullName.StartsWith("CGCS/",StringComparison.Ordinal)) throw new InvalidDataException();
                string name = entry.FullName.Substring(5), file = Safe(target,name);
                if (!seen.Add(name)) throw new InvalidDataException(name);
                Directory.CreateDirectory(Path.GetDirectoryName(file));
                using (var output = new FileStream(file,FileMode.CreateNew,FileAccess.Write))
                using (var input = entry.Open()) input.CopyTo(output);
                if (Hash(file) != List[name]) throw new InvalidDataException(name);
            }
        }
        if (seen.Count != List.Count) throw new InvalidDataException("Incomplete installer");
    }
    static void Test() {
        string dir = Path.Combine(Path.GetTempPath(),"cgcs-test-"+Guid.NewGuid().ToString("N"));
        Extract(dir);
        string sample = Safe(dir,"examples/01-Robot.cgcs");
        File.AppendAllText(sample,"test");
        File.WriteAllText(Path.Combine(dir,"local.txt"),"test");
        RemoveFiles(dir);
        if (!File.Exists(sample) || !File.Exists(Path.Combine(dir,"local.txt")) || File.Exists(Path.Combine(dir,"cgcs.exe"))) throw new Exception();
        File.Delete(sample);
        File.Delete(Path.Combine(dir,"local.txt"));
        Directory.Delete(Path.GetDirectoryName(sample),false);
        Directory.Delete(dir,false);
    }
    static void Install() {
        CheckPath(Parent);
        string stage = Path.Combine(Parent,"stage-"+Guid.NewGuid().ToString("N"));
        if (Directory.Exists(Folder)) throw new IOException("请先卸载同版本，并保留自己的文件。\nPlease move any remaining user files after uninstalling this version.\n"+Folder);
        try {
            Extract(stage);
            using (var input = Resource("remove")) {
                if (File.Exists(Remover)) {
                    if (Hash(Remover) != "@REMOVE_HASH@") throw new IOException("An earlier removal utility exists. Please inspect "+Remover);
                } else using (var output = new FileStream(Remover,FileMode.CreateNew,FileAccess.Write)) input.CopyTo(output);
            }
            if (Hash(Remover) != "@REMOVE_HASH@") throw new InvalidDataException(Remover);
            Directory.Move(stage,Folder);
        } finally { if (Directory.Exists(stage)) RemoveFiles(stage); }
        using (var key = Registry.CurrentUser.CreateSubKey(Key)) {
            key.SetValue("DisplayName",Title);
            key.SetValue("DisplayVersion",Version);
            key.SetValue("DisplayIcon",Path.Combine(Folder,"cgcs.exe"));
            key.SetValue("InstallLocation",Folder);
            key.SetValue("UninstallString","\""+Remover+"\"");
            key.SetValue("NoModify",1); key.SetValue("NoRepair",1);
        }
        Links(true);
    }
#endif
    [STAThread]
    static int Main(string[] args) {
        bool test = args.Length == 1 && args[0] == "--self-test";
        try {
            using (var r = new StreamReader(Resource("manifest"))) {
                string line;
                while ((line = r.ReadLine()) != null) List.Add(line.Substring(66),line.Substring(0,64));
            }
            if (!List.ContainsKey("cgcs.exe")) throw new InvalidDataException("Missing executable");
#if REMOVE
            if (args.Length != 0 || MessageBox.Show("卸载此版本？已改动的文件和个人工程将保留。\nRemove this version and keep personal files?",Title,MessageBoxButtons.YesNo,MessageBoxIcon.Question,MessageBoxDefaultButton.Button2)!=DialogResult.Yes) return 0;
            RemoveFiles(Folder);
            Links(false);
            Registry.CurrentUser.DeleteSubKey(Key,false);
            MessageBox.Show("已卸载。个人工程和卸载工具已保留。\nUninstalled. Modified files and the removal tool are kept.",Title);
#else
            if (test) { Test(); return 0; }
            if (!Environment.Is64BitOperatingSystem) throw new PlatformNotSupportedException("Windows x64 required");
            if (MessageBox.Show("为当前用户安装并创建桌面与开始菜单快捷方式？\nInstall for the current user and create shortcuts?\n\n"+Folder+"\n\n请先阅读发布页的许可条款。Please review the release license.",Title,MessageBoxButtons.OKCancel,MessageBoxIcon.Question)!=DialogResult.OK) return 0;
            using (var progress = new Form {Text=Title, Width=440, Height=120, ControlBox=false, StartPosition=FormStartPosition.CenterScreen}) {
                progress.Controls.Add(new Label {Text="正在解压并验证文件…  Extracting and verifying files…", Dock=DockStyle.Fill, TextAlign=System.Drawing.ContentAlignment.MiddleCenter});
                progress.Controls.Add(new ProgressBar {Style=ProgressBarStyle.Marquee,Dock=DockStyle.Bottom});
                progress.Show(); progress.Refresh();
                Install();
            }
            if (MessageBox.Show("安装完成。现在启动 CGCS？\nInstallation complete. Start CGCS now?",Title,MessageBoxButtons.YesNo)==DialogResult.Yes)
                Process.Start(new ProcessStartInfo(Path.Combine(Folder,"cgcs.exe")) {WorkingDirectory=Folder});
#endif
            return 0;
        } catch (Exception e) {
            if (!test) MessageBox.Show(e.Message,Title,MessageBoxButtons.OK,MessageBoxIcon.Error);
            return 1;
        }
    }
}
