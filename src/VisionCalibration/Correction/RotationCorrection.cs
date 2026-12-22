
using System;
using VisionCalibration.Geometry;

namespace VisionCalibration.Correction
{
    /// <summary>
    /// R轴旋转坐标纠偏
    /// </summary>
    public class RotationCorrection
    {
        /// <summary>
        /// 根据旋转中心计算旋转后的坐标
        /// </summary>
        public static Point2D RotatePoint(
            Point2D point,
            Point2D center,
            double angleDegrees)
        {
            if (point == null || center == null)
                throw new ArgumentNullException("坐标不能为空");

            double radians = angleDegrees * Math.PI / 180.0;

            double cos = Math.Cos(radians);
            double sin = Math.Sin(radians);

            double dx = point.X - center.X;
            double dy = point.Y - center.Y;

            double x = center.X + dx * cos - dy * sin;
            double y = center.Y + dx * sin + dy * cos;

            return new Point2D(x, y);
        }

        /// <summary>
        /// 计算旋转后的坐标补偿量
        /// </summary>
        public static Point2D CalculateOffset(
            Point2D point,
            Point2D center,
            double angleDegrees)
        {
            Point2D rotated = RotatePoint(
                point, center, angleDegrees);

            return new Point2D(
                rotated.X - point.X,
                rotated.Y - point.Y);
        }

        /// <summary>
        /// 根据旋转角度计算纠偏后的坐标
        /// </summary>
        public static Point2D CorrectPosition(
            Point2D point,
            Point2D center,
            double angleDegrees)
        {
            return RotatePoint(
                point, center, angleDegrees);
        }
    }
}
