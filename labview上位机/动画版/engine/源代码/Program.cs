using System;
using System.IO;
using System.Windows.Forms;

namespace SmartGridAnimation
{
    internal static class Program
    {
        [STAThread]
        private static int Main(string[] args)
        {
            if (args.Length >= 1 && string.Equals(args[0], "--generate-examples", StringComparison.OrdinalIgnoreCase))
            {
                string directory = args.Length >= 2 ? args[1] : Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "示例数据");
                CsvFiles.GenerateExamples(directory);
                Console.WriteLine("Generated CSV examples: " + directory);
                return 0;
            }

            if (args.Length >= 1 && string.Equals(args[0], "--self-test", StringComparison.OrdinalIgnoreCase))
            {
                string directory = args.Length >= 2 ? args[1] : AppDomain.CurrentDomain.BaseDirectory;
                Directory.CreateDirectory(directory);
                return SelfTests.Run(directory);
            }

            if (args.Length == 2 && args[0] == "--test-ml-vectors")
                return SelfTests.TestModelVectors(args[1]);

            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new MainForm());
            return 0;
        }
    }
}
