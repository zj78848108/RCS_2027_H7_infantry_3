/**
 * @file math_utils.h
 * @brief 与机器人装配无关的公共数学常量、单位换算和限幅工具。
 * @note 首次整理保留原宏名和数值精度，不在迁移时统一近似值或改变求值方式。
 */
#ifndef RCS_MATH_UTILS_H
#define RCS_MATH_UTILS_H

/* 保留原来的语句宏语义；参数应为无额外副作用的变量或表达式。 */
#define VAL_LIMIT(x,min,max)  do{ \
                                    if ((x) > (max)) {(x) = (max);} \
                                    else if ((x) < (min)) {(x) = (min);} \
                                }while(0U)

/* 允许 CMSIS/math 先提供 PI，避免改变现有包含顺序下的取值。 */
#ifndef PI
#define PI 3.1415926535f
#endif
#define PI2 (PI * 2.0f)
#define Euler_Number 2.718281828459045f

/* 当前有效链路使用的度/弧度换算。 */
#define RadiansToDegrees 57.295779513f
#define DegreesToRadians 0.01745329251f

/* 历史名称的精度各不相同，暂保留，不能直接互设别名改变原表达式。 */
#define Angle_to_rad  0.01745329f
#define Rad_to_angle  57.2957732f
#define RAD_2_DEGREE 57.2957795f
#define DEGREE_2_RAD 0.01745329252f

/* 转速换算：rpm -> deg/s 或 rad/s，不包含任何机构减速比。 */
#define RPM_2_ANGLE_PER_SEC 6.0f
#define RPM_2_RAD_PER_SEC 0.104719755f

#endif /* RCS_MATH_UTILS_H */
