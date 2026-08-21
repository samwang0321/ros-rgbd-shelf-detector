# ROS RGB-D Shelf Detector

基於 **ROS Noetic、Intel RealSense D435i 與 PCL** 的櫃體物品偵測系統。

本專題利用 RGB-D 深度相機取得三維點雲資料，透過 CropBox、VoxelGrid、RANSAC、PassThrough 與 Euclidean Clustering 等點雲處理方法，分離櫃體底板與櫃內物品，並判斷目前櫃子是否存在物品。

本專案基於 `NU-MSR/nodelet_pcl_demo` 修改，並針對 Intel RealSense D435i、ROS Noetic 與鐵製櫃體環境進行調整。

---

## 1. 專題簡介

傳統櫃位狀態通常需要人工確認，本專題使用 Intel RealSense D435i 深度相機取得櫃內三維資訊，透過 PCL 點雲處理自動分離櫃體與物品。

目前系統可以完成：

* 擷取指定櫃體範圍
* 降低點雲資料量
* 自動偵測櫃體底板
* 排除底板與背板
* 擷取底板上方物品
* 將不同物品進行點雲分群
* 判斷櫃內是否存在物品
* 估計櫃內物品數量
* 透過 ROS Topic 輸出櫃位狀態

---

## 2. 系統架構

```text
Intel RealSense D435i
        │
        ▼
sensor_msgs/PointCloud2
        │
        ▼
CropBox
櫃體 ROI 擷取
        │
        ▼
VoxelGrid
點雲降採樣
        │
        ▼
RANSAC
SACMODEL_PERPENDICULAR_PLANE
        │
        ▼
ExtractIndices
底板 / 非底板分離
        │
        ▼
PassThrough
擷取底板上方物品
        │
        ▼
StatisticalOutlierRemoval
雜訊濾除
        │
        ▼
Euclidean Clustering
物品分群
        │
        ▼
Shelf Detector
        │
        ├── EMPTY
        └── OCCUPIED
```

---

## 3. 硬體環境

本專題實驗設備：

```text
Depth Camera : Intel RealSense D435i
Computer     : Ubuntu PC
Cabinet      : Metal Cabinet
```

由於金屬櫃底板可能因反射與表面紋理不足造成深度資料缺失，本實驗於櫃體底板放置霧面白色材質，以提升 RealSense 深度點雲的穩定性。

---

## 4. 軟體環境

```text
Ubuntu       : 20.04
ROS          : ROS1 Noetic
Python       : Python 3
PCL          : PCL 1.10
Camera       : Intel RealSense D435i
Workspace    : catkin
```

主要 ROS 套件：

```text
realsense2_camera
pcl_ros
pcl_conversions
nodelet
rgbd_launch
```

---

## 5. 安裝方式

建立 Catkin Workspace：

```bash
mkdir -p ~/catkin_ws_1/src
cd ~/catkin_ws_1/src
```

Clone 本專案：

```bash
git clone https://github.com/samwang0321/ros-rgbd-shelf-detector.git
```

安裝相依套件：

```bash
cd ~/catkin_ws_1

rosdep install \
--from-paths src \
--ignore-src \
-r \
-y
```

如果缺少相關套件，可以安裝：

```bash
sudo apt update

sudo apt install \
ros-noetic-pcl-ros \
ros-noetic-pcl-conversions \
ros-noetic-nodelet \
ros-noetic-rgbd-launch \
libpcl-dev
```

編譯：

```bash
cd ~/catkin_ws_1

catkin_make

source devel/setup.bash
```

---

## 6. RealSense D435i

確認 RealSense 是否成功偵測：

```bash
rs-enumerate-devices
```

啟動 RealSense：

```bash
roslaunch realsense2_camera rs_camera.launch \
enable_depth:=true \
enable_color:=true \
filters:=pointcloud
```

確認 PointCloud Topic：

```bash
rostopic list | grep points
```

正常應出現：

```text
/camera/depth/color/points
```

確認更新頻率：

```bash
rostopic hz /camera/depth/color/points
```

本實驗約為：

```text
30 Hz
```

PointCloud Frame：

```text
camera_depth_optical_frame
```

---

## 7. 執行方式

啟動完整點雲處理：

```bash
cd ~/catkin_ws_1

source devel/setup.bash

roslaunch nodelet_pcl_demo \
nodelet_table_extraction.launch \
source:=realsense
```

確認 RANSAC 已正確抓到櫃體底板後，更新底板模型：

```bash
rosservice call \
/table_cutoff/update_table_model "{}"
```

接著啟動櫃位判斷：

```bash
cd ~/catkin_ws_1/src/nodelet_pcl_demo/scripts

python3 shelf_detector.py
```

---

## 8. CropBox

CropBox 用來限制 RealSense 點雲的處理範圍，只保留櫃體內部。

座標系：

```text
camera_depth_optical_frame

X : 左右
Y : 上下
Z : 相機前後距離
```

可以使用：

```bash
rosrun rqt_reconfigure rqt_reconfigure
```

調整：

```text
min_x
max_x
min_y
max_y
min_z
max_z
```

目標是保留：

```text
櫃體底板
+
櫃內物品
```

並盡量排除：

```text
地板
牆壁
櫃體外部
櫃體背板
```

---

## 9. VoxelGrid

VoxelGrid 用來降低 PointCloud 點數，提高後續演算法運算效率。

流程：

```text
大量原始 Point
        │
        ▼
建立 Voxel
        │
        ▼
每個 Voxel 保留代表點
        │
        ▼
降低 PointCloud 數量
```

本系統使用約：

```text
leaf_size = 0.01 m
```

即約 1 cm。

---

## 10. RANSAC 底板偵測

原始 `SACMODEL_PLANE` 容易將櫃體背板或側板誤認為主要平面。

因此本專案使用：

```text
SACMODEL_PERPENDICULAR_PLANE
```

PCL Model Type：

```text
model_type = 9
```

並設定：

```text
axis = [0.0, 1.0, 0.0]
```

使 RANSAC 優先尋找法向量接近 Y 軸的水平底板。

主要參數：

```text
model_type         = 9
distance_threshold = 0.01
axis               = [0, 1, 0]
eps_angle          ≈ 0.35 rad
```

處理結果：

```text
底板
→ Inliers

其他物體
→ Outliers
```

---

## 11. ExtractIndices

RANSAC 找到平面後，使用 ExtractIndices 將點雲分離。

```text
RANSAC
   │
   ├── Inliers
   │     └── 櫃體底板
   │
   └── Outliers
         └── 非底板點雲
```

相關 Topic：

```text
/extract_indices/extract_inliers/output

/extract_indices/extract_outliers/output
```

---

## 12. PassThrough

PassThrough 用來只保留底板上方指定高度內的點。

例如：

```text
底板上方 2 cm
        │
        ▼
   偵測區域
        │
        ▼
底板上方 40 cm
```

如此可以排除底板附近的深度誤差，同時只保留櫃體內可能屬於物品的點雲。

---

## 13. 背板排除

由於鐵櫃背板也是大型平面，容易被視為障礙物，因此透過 CropBox 的 Z 軸範圍限制排除背板。

概念：

```text
Camera
  │
  ▼

[ Objects ]

     ← 保留區域 →

-------------------
Cabinet Back Panel
```

透過調整：

```text
max_z
```

使背板不進入後續 Clustering。

---

## 14. Statistical Outlier Removal

PassThrough 後的點雲仍可能包含 RealSense 深度雜訊，因此使用：

```text
StatisticalOutlierRemoval
```

移除周圍鄰近點過少的孤立點。

處理流程：

```text
物品點雲
+
零散雜訊
      │
      ▼
StatisticalOutlierRemoval
      │
      ▼
較乾淨的物品點雲
```

---

## 15. Euclidean Clustering

使用 Euclidean Cluster Extraction 將不同物品分群。

例如櫃內存在兩個物品：

```text
Object A        Object B

██████          █████
██████          █████
```

系統會輸出：

```text
cluster_1
cluster_2
```

相關 Topic：

```text
/cluster_1_cloud
/cluster_1_point

/cluster_2_cloud
/cluster_2_point

/cluster_3_cloud
/cluster_3_point
```

其中：

```text
cluster_X_cloud
```

為該 Cluster 的 PointCloud。

```text
cluster_X_point
```

為該 Cluster 的中心座標。

---

## 16. Cluster Filter

原始程式中：

```cpp
ec.setMinClusterSize(50);
```

容易將小型深度雜訊判斷成物品。

本專案依實際 RealSense 測試結果提高最小 Cluster Point 數，例如：

```cpp
ec.setMinClusterSize(130);
```

藉此降低小型雜訊被誤認為物品的機率。

---

## 17. Shelf Detector

`shelf_detector.py` 負責判斷目前櫃位狀態。

輸出包含：

```text
/shelf/occupied
/shelf/object_count
/shelf/status
```

### 空櫃

```text
Shelf: EMPTY
Object Count: 0
```

```text
/shelf/occupied = false
```

### 有物品

```text
Shelf: OCCUPIED
Object Count: 1
```

```text
/shelf/occupied = true
```

---

## 18. ROS Topics

主要輸入：

```text
/camera/depth/color/points
```

CropBox：

```text
/box_filter/cropbox/output
```

VoxelGrid：

```text
/cloud_downsampler/voxel/output
```

RANSAC：

```text
/normal_segmentation/segmentation/model
```

底板：

```text
/extract_indices/extract_inliers/output
```

非底板：

```text
/extract_indices/extract_outliers/output
```

PassThrough：

```text
/table_cutoff/cutoff/output
```

Clustering：

```text
/cluster_1_cloud
/cluster_2_cloud
/cluster_3_cloud
```

系統結果：

```text
/shelf/occupied
/shelf/object_count
/shelf/status
```

---

## 19. RViz

啟動：

```bash
rviz
```

Fixed Frame 建議：

```text
camera_depth_optical_frame
```

可以加入：

```text
/camera/depth/color/points

/box_filter/cropbox/output

/cloud_downsampler/voxel/output

/extract_indices/extract_inliers/output

/extract_indices/extract_outliers/output

/table_cutoff/cutoff/output

/cluster_1_cloud

/cluster_2_cloud

/cluster_3_cloud
```

藉此觀察每個點雲處理階段的結果。

---

## 20. 實驗結果

目前系統已完成：

```text
RealSense D435i PointCloud      ✓

CropBox ROI                     ✓

VoxelGrid                       ✓

RANSAC Shelf Plane Detection    ✓

Shelf Back Panel Removal        ✓

PassThrough                     ✓

Object PointCloud Extraction    ✓

Euclidean Clustering            ✓

Shelf Occupancy Detection       ✓
```

實驗中已成功將櫃體內不同物品分離成不同 Cluster，並透過 ROS Topic 輸出目前櫃位狀態。

---

## 21. 已知問題

金屬櫃體的反光與低紋理表面可能造成 RealSense 深度資料缺失。

例如：

```text
鐵櫃底板中心
→ Depth Missing
```

測試中於底板加入霧面白色材質後：

```text
Depth PointCloud
→ 顯著改善
```

後續可研究：

```text
RealSense IR Projector 調整

深度影像 Hole Filling

平面重建

多幀 PointCloud 融合

3D Occupancy Grid

物品可放置空間計算
```

---

## 22. 未來發展

目前系統主要完成：

```text
櫃子有沒有物品
```

未來可以進一步加入待放物品的：

```text
Width
Depth
Height
```

建立 3D Occupancy Grid，計算櫃體中是否存在足夠大的連續空間。

最終系統可發展為：

```text
AMR Navigation
      ↓
自動抵達櫃體
      ↓
RGB-D Scan
      ↓
Shelf Occupancy Detection
      ↓
Free Space Detection
      ↓
Placement Pose Generation
      ↓
自動放置物品
```

---

## 23. Original Project

本專案基於：

```text
NU-MSR/nodelet_pcl_demo
```

進行修改。

主要新增與修改內容包含：

```text
ROS Noetic 相容性調整

Intel RealSense D435i PointCloud

櫃體 CropBox ROI

SACMODEL_PERPENDICULAR_PLANE

底板方向限制

金屬櫃背板排除

Euclidean Cluster Filter

Shelf Occupancy Detection

shelf_detector.py

RViz Configuration
```

感謝原始專案作者提供 PCL Nodelet 點雲處理架構。
