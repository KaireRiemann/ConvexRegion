# Atomic binary extraction snapshot: 0=known free, 1=blocked.
# kr_param_map: occupied; ROG adapter: inflated occupied OR unknown.
# Index = (x*size[1] + y)*size[2] + z; origin is the minimum corner.
std_msgs/Header header
geometry_msgs/Point origin
float64 resolution
uint32[3] size
uint8[] occupied
uint32 map_seed
string scene
float64 clearance
float64 generation_seconds
