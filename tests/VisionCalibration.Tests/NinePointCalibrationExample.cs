
using System;
using System.Collections.Generic;
using VisionCalibration.Geometry;
using VisionCalibration.Calibration;

namespace VisionCalibration.Tests
{
    /// <summary>
    /// 九点标定测试案例
    /// </summary>
    public class NinePointCalibrationExample
    {
        public static void Run()
        {
            var pixelPoints = new List<Point2D>();
            var machinePoints = new List<Point2D>();

            // 生成3×3像素标定点
            for (int row = 0; row < 3; row++)
            {
                for (int col = 0; col < 3; col++)
                {
                    double u = col * 1000;
                    double v = row * 1000;

                    pixelPoints.Add(new Point2D(u, v));

                    // 模拟已知的像素到机械坐标关系
                    double x = 100 + 0.05 * u - 0.01 * v;
                    double y = 200 + 0.01 * u + 0.05 * v;

                    machinePoints.Add(new Point2D(x, y));
                }
            }

            // 执行九点标定
            var calibration = new AffineCalibration();

            calibration.Calibrate(
                pixelPoints,
                machinePoints);

            // 测试一个未参与标定的像素点
            var testPixel = new Point2D(500, 750);

            Point2D result =
                calibration.PixelToMachine(testPixel);

            Console.WriteLine("===== 九点标定测试 =====");

            Console.WriteLine(
                "输入像素坐标：" + testPixel);

            Console.WriteLine(
                "输出机械坐标：" + result);

            Console.WriteLine(
                "RMS误差：" +
                calibration.RmsError.ToString("F6"));

            Console.WriteLine(
                "最大误差：" +
                calibration.MaxError.ToString("F6"));

            Console.WriteLine(
                "反算像素坐标：" +
                calibration.MachineToPixel(result));
        }
    }
}
