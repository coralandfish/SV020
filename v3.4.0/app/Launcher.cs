// Build (Windows .NET Framework 4.x): csc /target:winexe /win32icon:app\sv020.ico /out:SV020.exe /reference:System.Windows.Forms.dll app\Launcher.cs
using System;
using System.IO;
using System.Diagnostics;
using System.Windows.Forms;
using System.Collections.Generic;
using System.Text;
using System.Reflection;

[assembly: AssemblyTitle("光迹 SV020")]
[assembly: AssemblyDescription("SV020 离线三维扫描工作站启动器")]
[assembly: AssemblyFileVersion("3.2.0.0")]
[assembly: AssemblyVersion("3.2.0.0")]

class Launcher
{
    [STAThread]
    static int Main(string[] args)
    {
        string root=AppDomain.CurrentDomain.BaseDirectory;
        string rt=Path.Combine(root,"runtime");
        bool check=Array.IndexOf(args,"--check")>=0;
        string action=check?"app\\verify_v32.py":("app\\studio.py"+
            (Array.IndexOf(args,"--demo")>=0?" --demo":(Array.IndexOf(args,"--quick")>=0?" --quick":"")));
        var history=new Queue<string>();
        DataReceivedEventHandler collect=delegate(object sender,DataReceivedEventArgs e)
        {
            if(String.IsNullOrEmpty(e.Data))return;
            lock(history){history.Enqueue(e.Data);while(history.Count>40)history.Dequeue();}
        };
        string msg="";
        int code=1;
        try
        {
            if(!File.Exists(Path.Combine(rt,"python.exe"))||!File.Exists(Path.Combine(root,"app","studio.py")))
                throw new IOException("请将 ZIP 完整解压。SV020.exe 应与 app、runtime 两个目录放在一起。");
            var start=new ProcessStartInfo(Path.Combine(rt,"python.exe"),"-B -X utf8 "+action);
            start.WorkingDirectory=root;
            start.UseShellExecute=false;
            start.CreateNoWindow=true;
            start.RedirectStandardOutput=start.RedirectStandardError=true;
            start.StandardOutputEncoding=start.StandardErrorEncoding=Encoding.UTF8;
            string win=Environment.GetFolderPath(Environment.SpecialFolder.Windows);
            start.EnvironmentVariables["PATH"]=rt+";"+Path.Combine(win,"System32")+";"+win;
            start.EnvironmentVariables["QT_PLUGIN_PATH"]=Path.Combine(rt,"plugins");
            start.EnvironmentVariables["QT_QPA_PLATFORM_PLUGIN_PATH"]=Path.Combine(rt,"plugins","platforms");
            start.EnvironmentVariables["QT_QPA_PLATFORM"]="windows";
            start.EnvironmentVariables["PYTHONIOENCODING"]="utf-8";
            using(var proc=new Process())
            {
                proc.StartInfo=start;
                proc.OutputDataReceived+=collect;
                proc.ErrorDataReceived+=collect;
                proc.Start();
                proc.BeginOutputReadLine(); proc.BeginErrorReadLine();
                proc.WaitForExit();code=proc.ExitCode;
            }
            if(code!=0)msg="工作站异常退出。请在完整解压后的文件夹中运行 Start.bat 查看启动信息。";
        }
        catch(Exception e){msg=e.Message;}
        if(check || code!=0)
        {
            try {
                string logs=Path.Combine(root,"app","results");
                Directory.CreateDirectory(logs);
                string path=Path.Combine(logs, (check?"selfcheck_":"startup_")+DateTime.Now.ToString("yyyyMMdd_HHmmss_fff")+".txt");
                File.WriteAllText(path,msg+Environment.NewLine+String.Join(Environment.NewLine,history.ToArray()),Encoding.UTF8);
                msg+="\r\n"+path;
            } catch(IOException){} catch(UnauthorizedAccessException){}
        }
        if(!check && code!=0)MessageBox.Show(msg,"光迹 SV020",MessageBoxButtons.OK,MessageBoxIcon.Warning);
        return code;
    }
}
