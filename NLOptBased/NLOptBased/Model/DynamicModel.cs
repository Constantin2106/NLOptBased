using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace NLOptBased.Model
{
    internal class DynamicModel
    {
        /*public static double Average(double[] x, double[] force, int k)
        {
            double[] v = x.Take(N + 1).ToArray();
            double[] F = x.Skip(N + 1).Take(N + 1).ToArray();

            double vk = v[k];
            double vk1 = v[k + 1];
            double Fk = F[k];
            double Fk1 = F[k + 1];

            double Rk = ResistanceForce.SpeedDependentResistant(vk);
            double Rk1 = ResistanceForce.SpeedDependentResistant(vk1);

            double aAverage = (Fk - Rk + Fk1 - Rk1) / 2.0 / m;
            double expected_vk1 = Math.Sqrt(Math.Max(vk * vk + 2.0 * deltaS * aAverage, 0)); // To prevent negative values
            double residual = vk1 - expected_vk1;

            //System.Diagnostics.Debug.WriteLine($"Residual[{k}] = {residual:F6}, vk={vk:F2}, vk+1={vk1:F2}, Fk={Fk:F2}");

            return residual;
        }*/
    }
}
