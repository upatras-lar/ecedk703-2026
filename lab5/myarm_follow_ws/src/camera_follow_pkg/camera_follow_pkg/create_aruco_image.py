import numpy as np
import cv2
import os


# some typical ArUco markers dictionaries
ArUco_dictionaries = {
	"4X4_50_20mm": cv2.aruco.DICT_4X4_50, "4X4_50_30mm": cv2.aruco.DICT_4X4_50, "4X4_50_40mm": cv2.aruco.DICT_4X4_50, "4X4_50_50mm": cv2.aruco.DICT_4X4_50, "4X4_50_100mm": cv2.aruco.DICT_4X4_50,
    "4X4_50_150mm": cv2.aruco.DICT_4X4_50, "4X4_50_200mm": cv2.aruco.DICT_4X4_50, "4X4_50_250mm": cv2.aruco.DICT_4X4_50, "4X4_50_300mm": cv2.aruco.DICT_4X4_50,
	"4X4_100_20mm": cv2.aruco.DICT_4X4_100, "4X4_100_30mm": cv2.aruco.DICT_4X4_100, "4X4_100_40mm": cv2.aruco.DICT_4X4_100, "4X4_100_50mm": cv2.aruco.DICT_4X4_100, "4X4_100_100mm": cv2.aruco.DICT_4X4_100,
    "4X4_100_150mm": cv2.aruco.DICT_4X4_100, "4X4_100_200mm": cv2.aruco.DICT_4X4_100, "4X4_100_250mm": cv2.aruco.DICT_4X4_100, "4X4_100_300mm": cv2.aruco.DICT_4X4_100,
    "4X4_250_20mm": cv2.aruco.DICT_4X4_250, "4X4_250_30mm": cv2.aruco.DICT_4X4_250, "4X4_250_40mm": cv2.aruco.DICT_4X4_250, "4X4_250_50mm": cv2.aruco.DICT_4X4_250, "4X4_250_100mm": cv2.aruco.DICT_4X4_250,
    "4X4_250_150mm": cv2.aruco.DICT_4X4_250, "4X4_250_200mm": cv2.aruco.DICT_4X4_250, "4X4_250_250mm": cv2.aruco.DICT_4X4_250, "4X4_250_300mm": cv2.aruco.DICT_4X4_250,
    "4X4_1000_20mm": cv2.aruco.DICT_4X4_1000, "4X4_1000_30mm": cv2.aruco.DICT_4X4_1000, "4X4_1000_40mm": cv2.aruco.DICT_4X4_1000, "4X4_1000_50mm": cv2.aruco.DICT_4X4_1000, "4X4_1000_100mm": cv2.aruco.DICT_4X4_1000,
    "4X4_1000_150mm": cv2.aruco.DICT_4X4_1000, "4X4_1000_200mm": cv2.aruco.DICT_4X4_1000, "4X4_1000_250mm": cv2.aruco.DICT_4X4_1000, "4X4_1000_300mm": cv2.aruco.DICT_4X4_1000,
	"5X5_50_20mm": cv2.aruco.DICT_5X5_50, "5X5_50_30mm": cv2.aruco.DICT_5X5_50, "5X5_50_40mm": cv2.aruco.DICT_5X5_50, "5X5_50_50mm": cv2.aruco.DICT_5X5_50, "5X5_50_100mm": cv2.aruco.DICT_5X5_50,
    "5X5_50_150mm": cv2.aruco.DICT_5X5_50, "5X5_50_200mm": cv2.aruco.DICT_5X5_50, "5X5_50_250mm": cv2.aruco.DICT_5X5_50, "5X5_50_300mm": cv2.aruco.DICT_5X5_50,
    "5X5_100_20mm": cv2.aruco.DICT_5X5_100, "5X5_100_30mm": cv2.aruco.DICT_5X5_100, "5X5_100_40mm": cv2.aruco.DICT_5X5_100, "5X5_100_50mm": cv2.aruco.DICT_5X5_100, "5X5_100_100mm": cv2.aruco.DICT_5X5_100,
    "5X5_100_150mm": cv2.aruco.DICT_5X5_100, "5X5_100_200mm": cv2.aruco.DICT_5X5_100, "5X5_100_250mm": cv2.aruco.DICT_5X5_100, "5X5_100_300mm": cv2.aruco.DICT_5X5_100,
    "5X5_250_20mm": cv2.aruco.DICT_5X5_250, "5X5_250_30mm": cv2.aruco.DICT_5X5_250, "5X5_250_40mm": cv2.aruco.DICT_5X5_250, "5X5_250_50mm": cv2.aruco.DICT_5X5_250, "5X5_250_100mm": cv2.aruco.DICT_5X5_250,
    "5X5_250_150mm": cv2.aruco.DICT_5X5_250, "5X5_250_200mm": cv2.aruco.DICT_5X5_250, "5X5_250_250mm": cv2.aruco.DICT_5X5_250, "5X5_250_300mm": cv2.aruco.DICT_5X5_250,
    "5X5_1000_20mm": cv2.aruco.DICT_5X5_1000, "5X5_1000_30mm": cv2.aruco.DICT_5X5_1000, "5X5_1000_40mm": cv2.aruco.DICT_5X5_1000, "5X5_1000_50mm": cv2.aruco.DICT_5X5_1000, "5X5_1000_100mm": cv2.aruco.DICT_5X5_1000,
    "5X5_1000_150mm": cv2.aruco.DICT_5X5_1000, "5X5_1000_200mm": cv2.aruco.DICT_5X5_1000, "5X5_1000_250mm": cv2.aruco.DICT_5X5_1000, "5X5_1000_300mm": cv2.aruco.DICT_5X5_1000,
    "6X6_50_20mm": cv2.aruco.DICT_6X6_50, "6X6_50_30mm": cv2.aruco.DICT_6X6_50, "6X6_50_40mm": cv2.aruco.DICT_6X6_50, "6X6_50_50mm": cv2.aruco.DICT_6X6_50, "6X6_50_100mm": cv2.aruco.DICT_6X6_50,
    "6X6_50_150mm": cv2.aruco.DICT_6X6_50, "6X6_50_200mm": cv2.aruco.DICT_6X6_50, "6X6_50_250mm": cv2.aruco.DICT_6X6_50, "6X6_50_300mm": cv2.aruco.DICT_6X6_50,
    "6X6_100_20mm": cv2.aruco.DICT_6X6_100, "6X6_100_30mm": cv2.aruco.DICT_6X6_100, "6X6_100_40mm": cv2.aruco.DICT_6X6_100, "6X6_100_50mm": cv2.aruco.DICT_6X6_100, "6X6_100_100mm": cv2.aruco.DICT_6X6_100,
    "6X6_100_150mm": cv2.aruco.DICT_6X6_100, "6X6_100_200mm": cv2.aruco.DICT_6X6_100, "6X6_100_250mm": cv2.aruco.DICT_6X6_100, "6X6_100_300mm": cv2.aruco.DICT_6X6_100,
    "6X6_250_20mm": cv2.aruco.DICT_6X6_250, "6X6_250_30mm": cv2.aruco.DICT_6X6_250, "6X6_250_40mm": cv2.aruco.DICT_6X6_250, "6X6_250_50mm": cv2.aruco.DICT_6X6_250, "6X6_250_100mm": cv2.aruco.DICT_6X6_250,
    "6X6_250_150mm": cv2.aruco.DICT_6X6_250, "6X6_250_200mm": cv2.aruco.DICT_6X6_250, "6X6_250_250mm": cv2.aruco.DICT_6X6_250, "6X6_250_300mm": cv2.aruco.DICT_6X6_250,
    "6X6_1000_20mm": cv2.aruco.DICT_6X6_1000, "6X6_1000_30mm": cv2.aruco.DICT_6X6_1000, "6X6_1000_40mm": cv2.aruco.DICT_6X6_1000, "6X6_1000_50mm": cv2.aruco.DICT_6X6_1000, "6X6_1000_100mm": cv2.aruco.DICT_6X6_1000,
    "6X6_1000_150mm": cv2.aruco.DICT_6X6_1000, "6X6_1000_200mm": cv2.aruco.DICT_6X6_1000, "6X6_1000_250mm": cv2.aruco.DICT_6X6_1000, "6X6_1000_300mm": cv2.aruco.DICT_6X6_1000,
    "7X7_50_20mm": cv2.aruco.DICT_7X7_50, "7X7_50_30mm": cv2.aruco.DICT_7X7_50, "7X7_50_40mm": cv2.aruco.DICT_7X7_50, "7X7_50_50mm": cv2.aruco.DICT_7X7_50, "7X7_50_100mm": cv2.aruco.DICT_7X7_50,
    "7X7_50_150mm": cv2.aruco.DICT_7X7_50, "7X7_50_200mm": cv2.aruco.DICT_7X7_50, "7X7_50_250mm": cv2.aruco.DICT_7X7_50, "7X7_50_300mm": cv2.aruco.DICT_7X7_50,
    "7X7_100_20mm": cv2.aruco.DICT_7X7_100, "7X7_100_30mm": cv2.aruco.DICT_7X7_100, "7X7_100_40mm": cv2.aruco.DICT_7X7_100, "7X7_100_50mm": cv2.aruco.DICT_7X7_100, "7X7_100_100mm": cv2.aruco.DICT_7X7_100,
    "7X7_100_150mm": cv2.aruco.DICT_7X7_100, "7X7_100_200mm": cv2.aruco.DICT_7X7_100, "7X7_100_250mm": cv2.aruco.DICT_7X7_100, "7X7_100_300mm": cv2.aruco.DICT_7X7_100,
    "7X7_250_20mm": cv2.aruco.DICT_7X7_250, "7X7_250_30mm": cv2.aruco.DICT_7X7_250, "7X7_250_40mm": cv2.aruco.DICT_7X7_250, "7X7_250_50mm": cv2.aruco.DICT_7X7_250, "7X7_250_100mm": cv2.aruco.DICT_7X7_250,
    "7X7_250_150mm": cv2.aruco.DICT_7X7_250, "7X7_250_200mm": cv2.aruco.DICT_7X7_250, "7X7_250_250mm": cv2.aruco.DICT_7X7_250, "7X7_250_300mm": cv2.aruco.DICT_7X7_250,
    "7X7_1000_20mm": cv2.aruco.DICT_7X7_1000, "7X7_1000_30mm": cv2.aruco.DICT_7X7_1000, "7X7_1000_40mm": cv2.aruco.DICT_7X7_1000, "7X7_1000_50mm": cv2.aruco.DICT_7X7_1000, "7X7_1000_100mm": cv2.aruco.DICT_7X7_1000,
    "7X7_1000_150mm": cv2.aruco.DICT_7X7_1000, "7X7_1000_200mm": cv2.aruco.DICT_7X7_1000, "7X7_1000_250mm": cv2.aruco.DICT_7X7_1000, "7X7_1000_300mm": cv2.aruco.DICT_7X7_1000,
    "ORIGINAL_20mm": cv2.aruco.DICT_ARUCO_ORIGINAL,	"ORIGINAL_30mm": cv2.aruco.DICT_ARUCO_ORIGINAL,	"ORIGINAL_40mm": cv2.aruco.DICT_ARUCO_ORIGINAL,	"ORIGINAL_50mm": cv2.aruco.DICT_ARUCO_ORIGINAL,	"ORIGINAL_100mm": cv2.aruco.DICT_ARUCO_ORIGINAL,
	"ORIGINAL_150mm": cv2.aruco.DICT_ARUCO_ORIGINAL, "ORIGINAL_200mm": cv2.aruco.DICT_ARUCO_ORIGINAL, "ORIGINAL_250mm": cv2.aruco.DICT_ARUCO_ORIGINAL, "ORIGINAL_300mm": cv2.aruco.DICT_ARUCO_ORIGINAL,
}


aruco_type = "4X4_50_100mm"
aruco_dict = cv2.aruco.Dictionary_get(ArUco_dictionaries[aruco_type])
id = 1

print(f"ArUco type '{aruco_type}' with ID '{id}' created!")
marker_size = 1000
marker = np.zeros((marker_size, marker_size, 1), dtype = "uint8")
cv2.aruco.drawMarker(aruco_dict, id, marker_size, marker, 1)

script_dir = os.path.dirname(os.path.abspath(__file__))
mesh_dir = os.path.join(script_dir, "..", "meshes")
os.makedirs(mesh_dir, exist_ok = True)
marker_name = os.path.join(mesh_dir, f"aruco_{aruco_type}_{id}.png")
cv2.imwrite(marker_name, marker)
cv2.imshow("ArUco marker", marker)

cv2.waitKey(0)
cv2.destroyAllWindows()
