using System.Text;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Data;
using System.Windows.Documents;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Navigation;
using System.Windows.Shapes;

namespace NLOptBased
{
    /// <summary>
    /// Interaction logic for MainWindow.xaml
    /// </summary>
    public partial class MainWindow : Window
    {
        public MainWindow()
        {
            InitializeComponent();

            RunButton.Focus();
        }

        private void RunOptimization_Click(object sender, RoutedEventArgs e)
        {
            RunButton.IsEnabled = false;

            // Clear previous output
            outputData.Clear();
            outputData.AppendText("Running optimization. Please wait...\n");
            outputData.AppendText("========================================\n");
            outputData.AppendText("Optimization Results:\n");

            string[]? result = Solver.ForceBasedOptimizer.Run();
            if (result != null && result.Length > 0)
            {
                StringBuilder sb = new StringBuilder();
                foreach (string line in result)
                {
                    outputData.AppendText(line + "\n");
                }
            }
            else
            {
                outputData.AppendText("No result found.\n");
            }

            RunButton.IsEnabled = true;
        }
    }
}