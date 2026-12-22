
using System;

namespace VisionCalibration.Geometry
{
    /// <summary>
    /// 二维坐标点
    /// 用于存储相机像素坐标和机械坐标
    /// </summary>
    public class Point2D
    {
        /// <summary>
        /// X坐标
        /// </summary>
        public double X { get; set; }

        /// <summary>
        /// Y坐标
        /// </summary>
        public double Y { get; set; }

        public Point2D()
        {
        }

        public Point2D(double x, double y)
        {
            X = x;
            Y = y;
        }

        public override string ToString()
        {
            return string.Format(
                "X: {0:F3}, Y: {1:F3}", X, Y);
        }
    }
}
