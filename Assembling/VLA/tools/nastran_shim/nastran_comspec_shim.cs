// nastran_comspec_shim - command-interpreter shim for the MSC Nastran launcher
//
// WHY: the MSC Nastran 2022.2 launcher runs "c:\Windows\System32\Wbem\wmic ..."
// through the interpreter named in the COMSPEC environment variable and crashes
// (access violation) when wmic does not exist. WMIC has been removed from
// recent Windows 11 builds.
//
// WHAT: start Nastran with COMSPEC pointing to this program. Every command is
// forwarded unchanged to the real cmd.exe, except "wmic <alias> get <props>",
// which is answered here by querying WMI directly (the WMI service itself is
// still part of Windows; only the wmic command-line tool is gone).
//
// Optional environment variables:
//   NASTRAN_SHIM_LOG       file where every received command line is appended
//   NASTRAN_SHIM_REAL_CMD  real interpreter (default C:\Windows\System32\cmd.exe)
//
// Build (no extra tools needed, .NET Framework compiler shipped with Windows):
//   csc /nologo /optimize /r:System.Management.dll /out:nastran_comspec_shim.exe nastran_comspec_shim.cs
//   (csc.exe is in the folder C:/Windows/Microsoft.NET/Framework64/v4.0.30319)
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Management;
using System.Text;

class NastranComspecShim
{
    static readonly Dictionary<string, string> Alias =
        new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase)
    {
        { "cpu", "Win32_Processor" },
        { "computersystem", "Win32_ComputerSystem" },
        { "os", "Win32_OperatingSystem" },
        { "memorychip", "Win32_PhysicalMemory" },
        { "bios", "Win32_BIOS" },
        { "csproduct", "Win32_ComputerSystemProduct" },
        { "baseboard", "Win32_BaseBoard" },
        { "logicaldisk", "Win32_LogicalDisk" },
        { "nic", "Win32_NetworkAdapter" },
        { "nicconfig", "Win32_NetworkAdapterConfiguration" },
        { "process", "Win32_Process" }
    };

    static int Main()
    {
        // Arguments exactly as received. The C runtime of the caller does not quote
        // the program name, so when this file lives in a folder with spaces the
        // command line cannot be split at the first blank: the arguments of an
        // interpreter always start with a switch ("/c ...", "/S /D /c ...").
        string cl = Environment.CommandLine;
        string args;
        int sw = cl.IndexOf(" /", StringComparison.Ordinal);
        if (sw >= 0)
        {
            args = cl.Substring(sw);
        }
        else if (cl.StartsWith("\""))
        {
            int i = cl.IndexOf('"', 1);
            args = i < 0 ? "" : cl.Substring(i + 1);
        }
        else
        {
            args = "";
        }

        string log = Environment.GetEnvironmentVariable("NASTRAN_SHIM_LOG");
        if (!string.IsNullOrEmpty(log))
        {
            try { File.AppendAllText(log, args + "\r\n"); } catch { }
        }

        int w = args.IndexOf("wmic", StringComparison.OrdinalIgnoreCase);
        if (w >= 0 && args.IndexOf(" get ", w, StringComparison.OrdinalIgnoreCase) > 0)
        {
            try
            {
                Console.Out.Write(AnswerWmic(args.Substring(w + 4)));
                Console.Out.Flush();
                return 0;
            }
            catch (Exception e)
            {
                if (!string.IsNullOrEmpty(log))
                {
                    try { File.AppendAllText(log, "  shim: wmic emulation failed: " + e.Message + "\r\n"); } catch { }
                }
                // fall through to the real interpreter (same behaviour as without the shim)
            }
        }

        // The launcher redirects to "nul:" (old DOS spelling). Recent Windows builds
        // no longer treat it as the null device and create a file called "nul" (or
        // "nul)") in the job folder: use the plain device name instead.
        args = args.Replace(">nul:)", ">nul").Replace(">nul:", ">nul");

        string real = Environment.GetEnvironmentVariable("NASTRAN_SHIM_REAL_CMD");
        if (string.IsNullOrEmpty(real)) real = @"C:\Windows\System32\cmd.exe";
        var psi = new ProcessStartInfo(real, args);
        psi.UseShellExecute = false;
        using (var p = Process.Start(psi))
        {
            p.WaitForExit();
            return p.ExitCode;
        }
    }

    // "<alias> get <Prop1>,<Prop2> [/value]"  ->  text in the layout wmic prints
    static string AnswerWmic(string query)
    {
        query = query.Trim().Trim('"');
        bool valueFormat = query.IndexOf("/value", StringComparison.OrdinalIgnoreCase) >= 0
                        || query.IndexOf("/format:list", StringComparison.OrdinalIgnoreCase) >= 0;
        int g = query.IndexOf(" get ", StringComparison.OrdinalIgnoreCase);
        string alias = query.Substring(0, g).Trim();
        string rest = query.Substring(g + 5);
        int sl = rest.IndexOf('/');
        if (sl >= 0) rest = rest.Substring(0, sl);
        int rd = rest.IndexOfAny(new[] { '>', '|', '&' });   // ignore any redirection
        if (rd >= 0) rest = rest.Substring(0, rd);
        var props = new List<string>();
        foreach (string s in rest.Split(new[] { ',', ' ' }, StringSplitOptions.RemoveEmptyEntries)) props.Add(s);

        string cls;
        if (!Alias.TryGetValue(alias, out cls)) cls = alias;      // allow a class name directly

        var rows = new List<string[]>();
        using (var searcher = new ManagementObjectSearcher("SELECT * FROM " + cls))
        {
            foreach (ManagementObject mo in searcher.Get())
            {
                var row = new string[props.Count];
                for (int i = 0; i < props.Count; i++)
                {
                    object v = null;
                    try { v = mo[props[i]]; } catch { }
                    row[i] = v == null ? "" : v.ToString();
                }
                rows.Add(row);
            }
        }

        var sb = new StringBuilder();
        if (valueFormat)
        {
            sb.Append("\r\n");
            foreach (var row in rows)
            {
                sb.Append("\r\n");
                for (int i = 0; i < props.Count; i++) sb.Append(props[i] + "=" + row[i] + "\r\n");
                sb.Append("\r\n");
            }
            sb.Append("\r\n");
        }
        else
        {
            var width = new int[props.Count];
            for (int i = 0; i < props.Count; i++)
            {
                width[i] = props[i].Length;
                foreach (var row in rows) width[i] = Math.Max(width[i], row[i].Length);
                width[i] += 2;
            }
            for (int i = 0; i < props.Count; i++) sb.Append(props[i].PadRight(width[i]));
            sb.Append("\r\n");
            foreach (var row in rows)
            {
                for (int i = 0; i < props.Count; i++) sb.Append(row[i].PadRight(width[i]));
                sb.Append("\r\n");
            }
            sb.Append("\r\n");
        }
        return sb.ToString();
    }
}
