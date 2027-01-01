// Full setup, delta setup and uninstaller share one target manifest. No elevated privileges.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Reflection;
using System.Security.Cryptography;
using System.Text.RegularExpressions;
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
#if UPDATE
    const string BaseVersion = "@BASE_VERSION@";
    static readonly string BaseFolder = Path.Combine(Parent, BaseVersion);
    static string SourceDirectory(string[] args) {
        if (args.Length == 0) return BaseFolder;
        if (args.Length != 2 || args[0] != "--source-dir" ||
            !Regex.IsMatch(args[1], @"^[a-zA-Z]:[\\/]") || args[1].IndexOf(':',2) >= 0)
            throw new ArgumentException("Expected --source-dir <absolute local application directory>");
        string source = Path.GetFullPath(args[1]).TrimEnd('\\');
        if (source.Length <= 2 || !Directory.Exists(source)) throw new DirectoryNotFoundException(source);
        return source;
    }
#endif
    static readonly string Remover = Path.Combine(Parent,"Remove-"+Version+"-@PAYLOAD_ID@.exe");
    static readonly Dictionary<string,string> List = new Dictionary<string,string>(StringComparer.OrdinalIgnoreCase);
    static Stream Resource(string name) { return Assembly.GetExecutingAssembly().GetManifestResourceStream(name); }
    static string Hash(string file) {
        using (var f = File.OpenRead(file))
        using (var h = SHA256.Create()) return BitConverter.ToString(h.ComputeHash(f)).Replace("-","").ToLowerInvariant();
    }
    static void RejectLink(string path) {
        try {
            if ((File.GetAttributes(path) & FileAttributes.ReparsePoint) != 0)
                throw new IOException("Linked path: " + path);
        } catch (FileNotFoundException) { }
          catch (DirectoryNotFoundException) { }
    }
    static void CheckPath(string path) {
        for (var d = new DirectoryInfo(path); d != null; d = d.Parent)
            RejectLink(d.FullName);
    }
    static string Safe(string folder, string name) {
        if (!List.ContainsKey(name) || name.Split('/').Any(x => x == "" || x.EndsWith(".") || x.EndsWith(" ")
            || x.IndexOfAny(Path.GetInvalidFileNameChars()) >= 0
            || Regex.IsMatch(x, @"^(CON|PRN|AUX|NUL|COM[1-9]|LPT[1-9])(\.|$)", RegexOptions.IgnoreCase)))
            throw new InvalidDataException(name);
        string file = Path.GetFullPath(Path.Combine(folder, name));
        if (!file.StartsWith(folder+"\\",StringComparison.OrdinalIgnoreCase)) throw new InvalidDataException(name);
        CheckPath(Path.GetDirectoryName(file));
        RejectLink(file);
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
    static void WriteVerified(Stream input, string target, string name) {
        string file = Safe(target, name);
        Directory.CreateDirectory(Path.GetDirectoryName(file));
        bool created = false;
        try {
            using (var output = new FileStream(file,FileMode.CreateNew,FileAccess.Write)) {
                created = true;
                input.CopyTo(output);
            }
            if (Hash(file) != List[name]) throw new InvalidDataException("SHA-256: " + name);
        } catch {
            if (created) File.Delete(Safe(target, name));
            throw;
        }
    }
    static void Extract(string target, string source) {
#if UPDATE
        if (!Directory.Exists(source) || Hash(Safe(source,"cgcs.exe")) != "@BASE_HASH@")
            throw new InvalidDataException("未找到匹配的旧版 CGCS / Expected CGCS " + BaseVersion + "\n" + source);
#endif
        if (Directory.Exists(target)) throw new IOException("该目录已存在，请先卸载同版本或移走原有文件。\nFolder exists. Please uninstall this version first.\n"+target);
        CheckPath(target);
        Directory.CreateDirectory(target);
        var seen = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
        using (var zip = new ZipArchive(Resource("payload"),ZipArchiveMode.Read)) {
            foreach (var entry in zip.Entries) {
                if (!entry.FullName.StartsWith("CGCS/",StringComparison.Ordinal)) throw new InvalidDataException();
                string name = entry.FullName.Substring(5);
                if (!seen.Add(name)) throw new InvalidDataException(name);
                using (var input = entry.Open()) WriteVerified(input, target, name);
            }
        }
#if UPDATE
        // Only copy unchanged files from the old application, never user projects or stale files.
        foreach (var name in List.Keys) {
            if (seen.Contains(name)) continue;
            using (var input = File.OpenRead(Safe(source, name))) WriteVerified(input, target, name);
            seen.Add(name);
        }
#endif
        if (seen.Count != List.Count) throw new InvalidDataException("Incomplete installer");
    }
    static void Test(string source) {
        string dir = Path.Combine(Path.GetTempPath(),"cgcs-test-"+Guid.NewGuid().ToString("N"));
        // Exercise the same staging and atomic rename as a portable update, never register or launch.
        Install(source, dir, true);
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
    static void Install(string source, string destination, bool portable) {
        CheckPath(destination);
        string stage = Path.Combine(Path.GetDirectoryName(destination),"stage-"+Guid.NewGuid().ToString("N"));
        if (Directory.Exists(destination) || File.Exists(destination))
            throw new IOException("目标已存在，不会覆盖现有文件。\nTarget already exists. No files were replaced.\n"+destination);
        try {
            Extract(stage, source);
            if (portable) {
                // Keep the old portable folder untouched. No registry entries or shortcuts.
                Directory.Move(stage,destination);
                return;
            }
            RejectLink(Remover);
            using (var input = Resource("remove")) {
                if (File.Exists(Remover)) {
                    if (Hash(Remover) != "@REMOVE_HASH@") throw new IOException("An earlier removal utility exists. Please inspect "+Remover);
                } else using (var output = new FileStream(Remover,FileMode.CreateNew,FileAccess.Write)) input.CopyTo(output);
            }
            if (Hash(Remover) != "@REMOVE_HASH@") throw new InvalidDataException(Remover);
            Directory.Move(stage,destination);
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
        bool test = args.Length != 0 && args[0] == "--self-test";
        try {
            using (var r = new StreamReader(Resource("manifest"))) {
                string line;
                while ((line = r.ReadLine()) != null) {
                    if (!Regex.IsMatch(line, @"^[a-f0-9]{64}  .+")) throw new InvalidDataException("Invalid manifest");
                    List.Add(line.Substring(66),line.Substring(0,64));
                }
            }
            if (!List.ContainsKey("cgcs.exe")) throw new InvalidDataException("Missing executable");
#if REMOVE
            if (args.Length != 0 || MessageBox.Show("卸载此版本？已改动的文件和个人工程将保留。\nRemove this version and keep personal files?",Title,MessageBoxButtons.YesNo,MessageBoxIcon.Question,MessageBoxDefaultButton.Button2)!=DialogResult.Yes) return 0;
            RemoveFiles(Folder);
            Links(false);
            Registry.CurrentUser.DeleteSubKey(Key,false);
            MessageBox.Show("已卸载。个人工程和卸载工具已保留。\nUninstalled. Modified files and the removal tool are kept.",Title);
#else
            string source = null, destination = Folder;
            bool portable = false;
            string prompt = "为当前用户安装并创建桌面与开始菜单快捷方式？\nInstall for the current user and create shortcuts?";
#if UPDATE
            source = SourceDirectory(test ? args.Skip(1).ToArray() : args);
            portable = !String.Equals(source, BaseFolder, StringComparison.OrdinalIgnoreCase);
            if (portable) {
                destination = Path.Combine(Path.GetDirectoryName(source),"CGCS-"+Version);
                prompt = "创建新版免安装目录？\nCreate a new portable copy?";
            }
            prompt = "CGCS " + BaseVersion + " → " + Version + "\n" + prompt
                + "\n旧版及个人文件将保留。\nThe old version and personal files will be retained.";
#endif
            if (test) { Test(source); return 0; }
            if (!Environment.Is64BitOperatingSystem) throw new PlatformNotSupportedException("Windows x64 required");
            if (MessageBox.Show(prompt+"\n\n"+destination+"\n\n请先阅读发布页的许可条款。Please review the release license.",Title,MessageBoxButtons.OKCancel,MessageBoxIcon.Question)!=DialogResult.OK) return 0;
            using (var progress = new Form {Text=Title, Width=440, Height=120, ControlBox=false, StartPosition=FormStartPosition.CenterScreen}) {
                progress.Controls.Add(new Label {Text="正在解压并验证文件…  Extracting and verifying files…", Dock=DockStyle.Fill, TextAlign=System.Drawing.ContentAlignment.MiddleCenter});
                progress.Controls.Add(new ProgressBar {Style=ProgressBarStyle.Marquee,Dock=DockStyle.Bottom});
                progress.Show(); progress.Refresh();
                Install(source, destination, portable);
            }
            if (MessageBox.Show("安装完成。现在启动 CGCS？\nInstallation complete. Start CGCS now?",Title,MessageBoxButtons.YesNo)==DialogResult.Yes)
                Process.Start(new ProcessStartInfo(Path.Combine(destination,"cgcs.exe")) {WorkingDirectory=destination});
#endif
            return 0;
        } catch (Exception e) {
            var message = e.Message;
#if UPDATE
            message += "\n旧版未被覆盖。如有需要，请从官方发布页下载完整安装包。\nYour old version is unchanged. Full installer:\nhttps://github.com/zjuxueyu/CGCS-Community/releases/latest";
#endif
            if (test) Console.Error.WriteLine(message);
            else MessageBox.Show(message,Title,MessageBoxButtons.OK,MessageBoxIcon.Error);
            return 1;
        }
    }
}
