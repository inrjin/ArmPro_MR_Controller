using System;
using System.Collections.Generic;
using System.IO;
using System.Reflection;
using NUnit.Framework.Api;
using NUnit.Framework.Interfaces;
using NUnit.Framework.Internal;

internal static class Program
{
    private static int Main(string[] args)
    {
        Console.WriteLine("ArmPi core NUnit tests on .NET " + Environment.Version);
        Console.WriteLine("Uses the production C# files and Unity's cached NUnit assembly; this is not a Unity Editor or Quest run.");
        var runner = new NUnitTestAssemblyRunner(new DefaultTestAssemblyBuilder());
        runner.Load(Assembly.GetExecutingAssembly(), new Dictionary<string, object>
        {
            { "NumberOfTestWorkers", 0 }
        });
        ITestResult result = runner.Run(TestListener.NULL, TestFilter.Empty);
        if (args.Length > 0) File.WriteAllText(args[0], result.ToXml(true).OuterXml);
        PrintFailures(result);
        Console.WriteLine("Passed " + result.PassCount + ", failed " + result.FailCount +
            ", skipped " + result.SkipCount + ", inconclusive " + result.InconclusiveCount);
        return result.FailCount == 0 && result.PassCount > 0 ? 0 : 1;
    }

    private static void PrintFailures(ITestResult result)
    {
        if (result.HasChildren)
        {
            foreach (ITestResult child in result.Children) PrintFailures(child);
        }
        else if (result.ResultState.Status == TestStatus.Failed)
        {
            Console.WriteLine("[FAIL] " + result.FullName);
            Console.WriteLine(result.Message);
            Console.WriteLine(result.StackTrace);
        }
    }
}
