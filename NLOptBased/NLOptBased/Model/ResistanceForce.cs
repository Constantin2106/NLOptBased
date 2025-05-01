using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace NLOptBased.Model
{
    internal class ResistanceForce
    {
        /*
         https://en.wikipedia.org/wiki/Rail_vehicle_resistance
         */

        public static double SpeedDependentResistant(double speed, double acceleration = 0.0)
        { 
            double resistantForce = 0.0;
            const double a = 1000;
            const double b = 30;
            const double c = 2;
            resistantForce = a + b * speed + c * speed * speed;

            return resistantForce;
        }



        public double RollingResistance { get; set; } = 0.01; // Coefficient of rolling resistance
        public double AirResistance { get; set; } = 0.3; // Coefficient of air resistance
        public double FrontalArea { get; set; } = 2.5; // Frontal area in m^2
        public double AirDensity { get; set; } = 1.225; // Air density in kg/m^3
        public ResistanceForce(double rollingResistance, double airResistance, double frontalArea, double airDensity)
        {
            RollingResistance = rollingResistance;
            AirResistance = airResistance;
            FrontalArea = frontalArea;
            AirDensity = airDensity;
        }
        public double CalculateRollingResistance(double speed)
        {
            return RollingResistance * speed;
        }
        public double CalculateAirResistance(double speed)
        {
            return 0.5 * AirDensity * AirResistance * FrontalArea * Math.Pow(speed, 2);
        }
    }
}
