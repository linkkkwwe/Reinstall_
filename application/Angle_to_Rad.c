#include "Angle_to_Rad.h"

/**
 * 有限位版：最终弧度严格限制在你输入的rad_min ~ rad_max之间
 * @param ecd        ：原始编码值
 * @param ecd_min    ：编码值的原始最小值（比如编码器的0）
 * @param ecd_max    ：编码值的原始最大值（比如编码器的4096）
 * @param rad_min    ：你想要的弧度最小值（比如-π/2）
 * @param rad_max    ：你想要的弧度最大值（比如π/2）
 * @return           ：卡在rad_min~rad_max之间的弧度值
 */
 //将ecd的比例转成rad中的比例
fp32 ecd_to_range_limited(uint16_t ecd, uint16_t ecd_min, uint16_t ecd_max, fp32 rad_min, fp32 rad_max)
{

    fp32 norm = (fp32)(ecd - ecd_min) / (fp32)(ecd_max - ecd_min);
   
    fp32 rad = rad_min + norm * (rad_max - rad_min);
    
    // 3. 核心：把弧度限位到你输入的rad_min~rad_max之间
    if (rad < rad_min) {
        rad = rad_min; // 弧度太小，强制改成你给的最小值
    }
    if (rad > rad_max) {
        rad = rad_max; // 弧度太大，强制改成你给的最大值
    }

    return rad;
}

/**
 * 无限位版：弧度直接映射到你输入的范围，不限位（可能超出rad_min/rad_max）
 * @param ecd        ：原始编码值
 * @param ecd_min    ：编码值的原始最小值（比如编码器的0）
 * @param ecd_max    ：编码值的原始最大值（比如编码器的4096）
 * @param rad_min    ：你想要的弧度最小值（比如-π）
 * @param rad_max    ：你想要的弧度最大值（比如π）
 * @return           ：直接映射的弧度值（可能超出rad_min~rad_max）
 */
 fp32 ecd_to_range_unlimited(uint16_t ecd, uint16_t ecd_min, uint16_t ecd_max, fp32 rad_min, fp32 rad_max)
{
    
    fp32 norm = (fp32)(ecd - ecd_min) / (fp32)(ecd_max - ecd_min);
  
    fp32 rad = rad_min + norm * (rad_max - rad_min);

    return rad;
}
