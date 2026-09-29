import cv2
import numpy as np
import math
import time

# =========================================================================
# --- STATIC GLOBAL CONFIGURATIONS & ALLOCATIONS (Built Once on Startup) ---
# =========================================================================

# --- LIMELIGHT 3A CALIBRATION (RESCALED FOR 640x480) ---
HORIZONTAL_FOV = 54.505
VERTICAL_FOV = 42.239
FOCAL_LENGTH = 622.001  # From calibration file for Logitech C920 640x480

# --- OBJECT TARGET TYPES CONFIGURATION (HALVED RADIUS BOUNDS) ---
TARGET_TYPES = {
    'Pollen': {'diameter': 2.8, 'min_r': 7, 'max_r': 55},
    'Nectar': {'diameter': 3.6, 'min_r': 10, 'max_r': 70}
}

COLOR_CONFIGS = {
    'Yellow': {
        'id': 1,
        'type': 'Pollen',
        'hsv_min': (20, 100, 60),
        'hsv_max': (50, 255, 255),
        'ui_color': (0, 255, 255)  
    },
    'Red': {
        'id': 2,
        'type': 'Nectar',
        'hsv_min1': (0, 80, 60),    'hsv_max1': (20, 255, 255),
        'hsv_min2': (160, 50, 100), 'hsv_max2': (180, 255, 255),
        'ui_color': (0, 0, 255)  
    },
    'Blue': {
        'id': 3,
        'type': 'Nectar',
        'hsv_min': (90, 140, 25),
        'hsv_max': (130, 255, 255),
        'ui_color': (255, 0, 0)  
    }
}

CODE_TO_COLOR_NAME = {1: 'Yellow', 2: 'Red', 3: 'Blue'}

# --- OPTIMIZATION: STRUCTURING ELEMENTS ALLOCATED GLOBALLY ONCE ---
KERNEL_POLLEN = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
KERNEL_NECTAR = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15))

# --- OPTIMIZATION: ALL ENCLOSING ANNOTATION LOOKUPS BUILT ONCE ---
ANGLES_RAD = [2 * math.pi * i / 16 for i in range(16)]
COS_ANGLES = [math.cos(a) for a in ANGLES_RAD]
SIN_ANGLES = [math.sin(a) for a in ANGLES_RAD]

# --- PERSISTENT TEMPORAL STATE ---
SMOOTHED_X = None
SMOOTHED_Y = None
SMOOTHED_R = None
SMOOTHED_LABEL = None
SMOOTHED_TYPE = None
SMOOTHED_COLOR = (0, 255, 0)

# =========================================================================
# --- RUNTIME PIPELINE UTILITIES ---
# =========================================================================

def calculate_distance_and_angles(x, y, w, target_type, img_width, img_height):
    if w <= 0 or img_width <= 0:
        return 0, 0, 0
    known_width = TARGET_TYPES[target_type]['diameter']
    distance = (known_width * FOCAL_LENGTH) / w 
    horizontal_angle = (x - img_width / 2.0) * (HORIZONTAL_FOV / img_width)
    vertical_angle = (img_height / 2.0 - y) * (VERTICAL_FOV / img_height)
    return distance, horizontal_angle, vertical_angle

def runPipeline(image, llrobot):
    global SMOOTHED_X, SMOOTHED_Y, SMOOTHED_R, SMOOTHED_LABEL, SMOOTHED_TYPE, SMOOTHED_COLOR
    start_time = time.time()
    img_height, img_width = image.shape[:2]
    
    annotated_image = image.copy()
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

    # 1. PARSE PREFERENCES & CONFIGURE FALLBACK MODE
    robot_preferences = []
    use_any_color_mode = False

    if llrobot is not None and len(llrobot) > 0:
        for val in llrobot:
            code = int(round(val))
            if code in CODE_TO_COLOR_NAME:
                robot_preferences.append(CODE_TO_COLOR_NAME[code])
                
    if len(robot_preferences) == 0:
        use_any_color_mode = True
        colors_to_process = ['Yellow', 'Red', 'Blue']
    else:
        colors_to_process = robot_preferences

    # 2. RUN PERFORMANCE-PROVEN MULTI-PASS GENERATION
    candidates_list = []

    for color_name in colors_to_process:
        config = COLOR_CONFIGS[color_name]
        
        if color_name == 'Yellow':
            color_mask = cv2.inRange(hsv, config['hsv_min'], config['hsv_max'])
            color_mask = cv2.morphologyEx(color_mask, cv2.MORPH_OPEN, KERNEL_POLLEN)
            color_mask = cv2.morphologyEx(color_mask, cv2.MORPH_CLOSE, KERNEL_POLLEN)
        elif color_name == 'Red':
            mask1 = cv2.inRange(hsv, config['hsv_min1'], config['hsv_max1'])
            mask2 = cv2.inRange(hsv, config['hsv_min2'], config['hsv_max2'])
            color_mask = cv2.bitwise_or(mask1, mask2)
            color_mask = cv2.morphologyEx(color_mask, cv2.MORPH_CLOSE, KERNEL_NECTAR)
        else:
            color_mask = cv2.inRange(hsv, config['hsv_min'], config['hsv_max'])
            color_mask = cv2.morphologyEx(color_mask, cv2.MORPH_CLOSE, KERNEL_NECTAR)
            
        if cv2.countNonZero(color_mask) > 0:
            dist_transform = cv2.distanceTransform(color_mask, cv2.DIST_L2, 5)
            _, max_val, _, max_loc = cv2.minMaxLoc(dist_transform)
            
            t_type = config['type']
            min_r = TARGET_TYPES[t_type]['min_r']
            
            if max_val >= min_r:
                est_dist = (TARGET_TYPES[t_type]['diameter'] * FOCAL_LENGTH) / (max_val * 2.0)
                
                candidates_list.append({
                    'cx': float(max_loc[0]),
                    'cy': float(max_loc[1]),
                    'est_r': float(max_val),
                    'label': color_name,
                    'type': t_type,
                    'ui_color': config['ui_color'],
                    'est_dist': est_dist
                })

    # 3. FILTER BY PREFERENCE TIER OR GLOBAL CLOSENESS (INCHES)
    best_candidate = None
    
    if len(candidates_list) > 0:
        if use_any_color_mode:
            best_candidate = min(candidates_list, key=lambda x: x['est_dist'])
        else:
            for preferred_color in robot_preferences:
                tier_candidates = [c for c in candidates_list if c['label'] == preferred_color]
                if len(tier_candidates) > 0:
                    best_candidate = min(tier_candidates, key=lambda x: x['est_dist'])
                    break 

    # 4. ADAPTIVE TEMPORAL SMOOTHING
    if best_candidate is not None:
        if SMOOTHED_R is None or SMOOTHED_LABEL != best_candidate['label']:
            SMOOTHED_X = best_candidate['cx']
            SMOOTHED_Y = best_candidate['cy']
            SMOOTHED_R = best_candidate['est_r']
        else:
            movement_distance = math.sqrt((best_candidate['cx'] - SMOOTHED_X)**2 + (best_candidate['cy'] - SMOOTHED_Y)**2)
            alpha = float(np.clip(0.25 + (movement_distance / 20.0), 0.25, 0.85))
            
            SMOOTHED_X = (alpha * best_candidate['cx']) + ((1 - alpha) * SMOOTHED_X)
            SMOOTHED_Y = (alpha * best_candidate['cy']) + ((1 - alpha) * SMOOTHED_Y)
            SMOOTHED_R = (alpha * best_candidate['est_r']) + ((1 - alpha) * SMOOTHED_R)
        
        SMOOTHED_LABEL = best_candidate['label']
        SMOOTHED_TYPE = best_candidate['type']
        SMOOTHED_COLOR = best_candidate['ui_color']
    else:
        SMOOTHED_X, SMOOTHED_Y, SMOOTHED_R, SMOOTHED_LABEL, SMOOTHED_TYPE = None, None, None, None, None

    # 5. ANNOTATION GENERATION WITH CACHED TRIG TABLES
    processing_time = time.time() - start_time
    fps = 1.0 / processing_time if processing_time > 0 else 0
    cv2.putText(annotated_image, f"FPS: {fps:.1f}", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    contours = []
    distance = 0
    
    if SMOOTHED_R is not None:
        cx_int, cy_int, r_int = int(SMOOTHED_X), int(SMOOTHED_Y), int(SMOOTHED_R)
        
        cv2.circle(annotated_image, (cx_int, cy_int), r_int, SMOOTHED_COLOR, 2)
        cv2.circle(annotated_image, (cx_int, cy_int), 2, (0, 0, 255), -1)

        distance, h_angle, v_angle = calculate_distance_and_angles(
            SMOOTHED_X, SMOOTHED_Y, SMOOTHED_R * 2.0, SMOOTHED_TYPE, img_width, img_height)

        label = f"{SMOOTHED_LABEL}: {distance:.1f}in"
        cv2.putText(annotated_image, label, (cx_int - r_int, max(cy_int - r_int - 10, 20)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, SMOOTHED_COLOR, 1)

        # Uses our highly efficient, pre-cached trig lookups for drawing the 16-point circle
        points = [[int(cx_int + r_int * COS_ANGLES[i]), int(cy_int + r_int * SIN_ANGLES[i])] for i in range(16)]
        contours.append(np.array(points, dtype=np.int32))

    if SMOOTHED_R is not None:
        type_id = 1 if SMOOTHED_TYPE == 'Pollen' else 2
        llpython = [1, round(fps, 1), SMOOTHED_X, SMOOTHED_Y, distance, h_angle, v_angle, type_id]
    else:
        llpython = [0, round(fps, 1)]
        
    return contours, annotated_image, llpython
