
using NLoptNet;
using Spire.Xls;
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

using NLOptBased.Model;
using NLOptBased.Solver;


namespace NLOptBased.Result
{
    internal class Results
    {
        static readonly string[] iterationHeaders = { "Objective function", "Time", "Energy" };
        static readonly string[] trajectoryHeaders = { "Distance [m]", "Time [s]", "Speed [m/s]", "Force [kN]", "Resistance [kN]", "Power [kW]", "Energy [kJ]" };
        
        public static string[]? Get(double[] optimalParams, double minf, NloptResult result, double Tmax, double deltaS, int forceIdx, string[,] iteration)
        {
            int iterationRows = iteration.GetLength(0);
            int iterationColumns = iteration.GetLength(1);
            // Extract speed and power vectors from x
            double[] speed = optimalParams.Take(forceIdx).ToArray();
            double[] force = optimalParams.Skip(forceIdx).Take(forceIdx).ToArray();

            int N = forceIdx - 1;
            string[] output = new string[N + 5];
            double totalTime = 0.0;
            double totalEnergy = 0.0;

            List<List<string>> dataList = new List<List<string>>();
            int dataListColumns = trajectoryHeaders.Length;

            // Add the iteration headers to the Excel output
            List<string> row = new List<string>();
            for (int i = 0; i < dataListColumns; ++i)
            {
                row.Add(i < iterationHeaders.Length ? iterationHeaders[i] : "");
            }
            dataList.Add(new List<string>(row));
            row.Clear();
            // Copy the iteration data to the Excel output
            for (int i = 0; i < iterationRows; ++i)
            {
                for (int j = 0; j < iterationColumns; ++j)
                {
                    row.Add(iteration[i, j]);
                }

                dataList.Add(new List<string>(row));
                row.Clear();
            }

            // Add the trajectory headers to the Excel output
            for (int i = 0; i < dataListColumns; ++i)
            {
                row.Add(trajectoryHeaders[i]);
            }
            dataList.Add(new List<string>(row));
            row.Clear();

            output[0] = $"{"Distance [m]",12}  {"Time [s]",12}  {"Speed [m/s]",10}  {"Force [kN]",11}  {"Resistance [kN]",11}  {"Power [kW]",11}  {"Energy [kJ]",11}";

            double prevDt = 0.0; // Time step at the previous segment, used to calculate total time correctly
            double prevDe = 0.0;// Energy at the previous segment, used to calculate total energy correctly
            for (int k = 0; k <= N; ++k)
            {
                double vk = k < N ? speed[k] : speed[k - 1];
                double vk1 = k < N ? speed[k + 1] : speed[k];
                
                // Distance 
                double distance = deltaS * k;
                // Total time
                totalTime += prevDt;
                // Tractive/Bracking force
                double Fk = force[k];
                // Resistance force
                //double Rk = (ForceBasedOptimizer.Resistance((vk + vk1) / 2.0) + (ForceBasedOptimizer.Resistance(vk) + ForceBasedOptimizer.Resistance(vk1)) / 2.0) / 2.0;
                double Rk = ExternalForce.Resistance(vk);
                // Power
                double P = ForceBasedOptimizer.Power(Fk, vk);
                
                // Time interval
                double dt = ForceBasedOptimizer.TimeAt(vk, vk1);
                prevDt = dt;
                // Total fule consumption (energy)
                totalEnergy += prevDe;
                prevDe = ForceBasedOptimizer.EnergyAt(P, dt);

                output[k + 1] = $"{distance,13:F0}  {totalTime,15:F0}  {speed[k],16:F1}  {Fk,18:F3}  {Rk,13:F3}  {P,18:F1}  {totalEnergy,12:F0}";

                dataList.Add(new List<string>(dataListColumns)
                { 
                    $"{distance:F0}",        // m
                    $"{totalTime:F0}",       // s
                    $"{speed[k]:F1}",        // m/s
                    $"{Fk:F3}",              // kN
                    $"{Rk:F3}",              // kN
                    $"{P:F1}",               // kW
                    $"{totalEnergy:F0}"      // kJ
                });
            }

            output[N + 2] = $"Objective function: {minf:F3}\tOptimization result: {result.ToString()}";

            dataList.Add(new List<string>(dataListColumns) { "Objective function", $"{minf:F3}" });

            int Nspeed = 20; // Number of a dropped speed to exclude staring and stopping stages
            var speedFragment = speed.Skip(Nspeed / 2).Take(N + 1 - Nspeed);
            double averageSpeed = speedFragment.Average();
            double sumOfSquaresOfDifferences = speedFragment.Select(val => (val - averageSpeed) * (val - averageSpeed)).Sum();
            double variance = sumOfSquaresOfDifferences / (speedFragment.Count() - Nspeed);
            double stdDeviation = Math.Sqrt(variance);
            double minSpeed = speedFragment.Min();
            double maxSpeed = speedFragment.Max();

            output[N + 3] = $"Requered time: {Tmax:F0}\tReal time: {totalTime:F0}";
            output[N + 4] = $"Average speed: {averageSpeed:F2}\tStandatd deviation: {stdDeviation:F2}\tMin speed: {minSpeed:F2}\tMax speed: {maxSpeed:F2}";

            dataList.Add(new List<string>(dataListColumns) { "Optimization result", $"{result.ToString()}" });
            dataList.Add(new List<string>(dataListColumns) { "Requered time", $"{Tmax:F0}" });
            dataList.Add(new List<string>(dataListColumns) { "Real time", $"{totalTime:F0}" });
            dataList.Add(new List<string>(dataListColumns) { "Average speed", $"{averageSpeed:F2}" });
            dataList.Add(new List<string>(dataListColumns) { "Standard deviation", $"{stdDeviation:F2}" });
            dataList.Add(new List<string>(dataListColumns) { "Min speed", $"{minSpeed:F2}" });
            dataList.Add(new List<string>(dataListColumns) { "Max speed", $"{maxSpeed:F2}" });

            // Save data to Excel file
            string filePath = "Results-E-T.xlsx";
            string sheetName = $"T {Tmax:F0}s";
            Results.SaveAsExcelFile(filePath, sheetName, dataList);

            return output;
        }

        public static void SaveAsExcelFile(string filePath, string sheetName, List<List<string>> data)
        {
            Workbook workbook;
            try
            {
                workbook = new Workbook();
                if (File.Exists(filePath))
                {
                    workbook.LoadFromFile(filePath);
                }

                Worksheet sheet = workbook.Worksheets.Add(sheetName);

                int rows = data.Count;

                for (int i = 0; i < rows; i++)
                {
                    int cols = data[i].Count;
                    for (int j = 0; j < cols; j++)
                    {
                        double number;
                        bool isNumber = double.TryParse(data[i][j], out number);
                        if (isNumber)
                        {
                            sheet.Range[i + 1, j + 1].NumberValue = number; // Excel uses 1-based indexing
                        }
                        else
                        {
                            sheet.Range[i + 1, j + 1].Text = data[i][j] != null ? data[i][j] : "";
                        }
                    }
                }

                workbook.SaveToFile(filePath);
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"\nError creating Excel file: {ex.Message}\n");
            }
        }
    }
}
