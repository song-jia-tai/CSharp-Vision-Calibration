
using System;
using System.Collections.Generic;
using VisionCalibration.Geometry;
using VisionCalibration.Calibration;

namespace VisionCalibration.Tests
{
    /// <summary>
    /// 仿射标定测试案例
    /// </summary>
    public class AffineCalibrationTests
    {
        public static void Run()
        {
            var pixelPoints = new List<Point2D>();
            var machinePoints = new List<Point2D>();

            // 生成3×3标定点
            for (int row = 0; row < 3; row++)
            {
                for (int col = 0; col < 3; col++)
                {
                    double u = col * 1000;
                    double v = row * 1000;

                    pixelPoints.Add(new Point2D(u, v));

                    double x = 100 + 0.05 * u - 0.01 * v;
                    double y = 200 + 0.01 * u + 0.05 * v;

                    machinePoints.Add(new Point2D(x, y));
                }
            }

            // 执行仿射标定
            var calibration = new AffineCalibration();

            calibration.Calibrate(
                pixelPoints,
                machinePoints);

            // 测试未参与标定的点
            var testPixel = new Point2D(500, 750);

            Point2D machine =
                calibration.PixelToMachine(testPixel);

            // 理论结果
            double expectedX = 117.5;
            double expectedY = 242.5;

            Console.WriteLine("===== 仿射标定测试 =====");

            Console.WriteLine(
                "输入像素坐标：" + testPixel);

            Console.WriteLine(
                "输出机械坐标：" + machine);

            Console.WriteLine(
                "理论机械坐标：X: 117.500, Y: 242.500");

            Console.WriteLine(
                "RMS误差：" +
                calibration.RmsError.ToString("F8"));

            Console.WriteLine(
                "最大误差：" +
                calibration.MaxError.ToString("F8"));

            // 验证正向转换
            if (Math.Abs(machine.X - expectedX) > 1e-6 ||
                Math.Abs(machine.Y - expectedY) > 1e-6)
            {
                throw new Exception("正向坐标转换测试失败");
            }

            // 验证反向转换
            Point2D backPixel =
                calibration.MachineToPixel(machine);

            Console.WriteLine(
                "反算像素坐标：" + backPixel);

            if (Math.Abs(backPixel.X - testPixel.X) > 1e-6 ||
                Math.Abs(backPixel.Y - testPixel.Y) > 1e-6)
            {
                throw new Exception("反向坐标转换测试失败");
            }

            Console.WriteLine("正向转换：PASS");
            Console.WriteLine("反向转换：PASS");
            Console.WriteLine("仿射标定测试完成！");
        }
    }
}
