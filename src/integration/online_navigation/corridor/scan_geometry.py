"""Fixed angular bins for SLAM; never turn a missing ray into free space."""
import math


def fixed_ranges(ranges, angle_min, angle_increment, count=360):
    if (not math.isfinite(angle_min) or not math.isfinite(angle_increment) or
            angle_increment==0 or type(count) is not int or count<8):
        raise ValueError('Invalid scan geometry')
    result=[float('nan')]*count
    increment=2*math.pi/count
    for i,value in enumerate(ranges):
        if not math.isfinite(value) or value<=0:continue
        angle=angle_min+i*angle_increment
        index=int(math.floor(((angle+math.pi)%(2*math.pi))/increment+.5))%count
        if math.isnan(result[index]) or value<result[index]:result[index]=float(value)
    return result
