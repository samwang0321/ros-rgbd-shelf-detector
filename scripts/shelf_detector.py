#!/usr/bin/env python3

import rospy
import math
from collections import deque, Counter

from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2

from std_msgs.msg import Bool, Int32, String


# ==============================
# 可調參數
# ==============================

# Cluster 至少多少有效點
MIN_POINTS = 130

# 中心座標最多允許跳動多少
# 0.03 = 3 cm
MAX_CENTER_JUMP = 0.04

# 至少累積幾幀才開始判斷
STABLE_FRAMES = 8

# 多久沒收到 cluster 視為消失
TIMEOUT = 0.5

# 最後物品數量做幾次投票
COUNT_HISTORY = 15


# ==============================
# 每個 cluster 的歷史資料
# ==============================

cluster_history = {
    1: deque(maxlen=STABLE_FRAMES),
    2: deque(maxlen=STABLE_FRAMES),
    3: deque(maxlen=STABLE_FRAMES)
}

last_seen = {
    1: rospy.Time(0),
    2: rospy.Time(0),
    3: rospy.Time(0)
}

count_history = deque(maxlen=COUNT_HISTORY)


def get_cloud_info(msg):
    """
    回傳：
    point_count
    centroid = (x, y, z)
    """

    points = list(
        pc2.read_points(
            msg,
            field_names=("x", "y", "z"),
            skip_nans=True
        )
    )

    point_count = len(points)

    if point_count == 0:
        return 0, None

    sx = 0.0
    sy = 0.0
    sz = 0.0

    for p in points:
        sx += p[0]
        sy += p[1]
        sz += p[2]

    centroid = (
        sx / point_count,
        sy / point_count,
        sz / point_count
    )

    return point_count, centroid


def process_cluster(cluster_id, msg):

    point_count, centroid = get_cloud_info(msg)

    # 點太少直接不要
    if point_count < MIN_POINTS:
        return

    if centroid is None:
        return

    cluster_history[cluster_id].append(centroid)
    last_seen[cluster_id] = rospy.Time.now()


def cluster1_callback(msg):
    process_cluster(1, msg)


def cluster2_callback(msg):
    process_cluster(2, msg)


def cluster3_callback(msg):
    process_cluster(3, msg)


def distance(p1, p2):

    return math.sqrt(
        (p1[0] - p2[0]) ** 2 +
        (p1[1] - p2[1]) ** 2 +
        (p1[2] - p2[2]) ** 2
    )


def cluster_is_stable(cluster_id):

    now = rospy.Time.now()

    # 太久沒收到
    if (now - last_seen[cluster_id]).to_sec() > TIMEOUT:
        cluster_history[cluster_id].clear()
        return False

    history = cluster_history[cluster_id]

    # 還沒累積夠
    if len(history) < STABLE_FRAMES:
        return False

    # 計算平均中心
    avg_x = sum(p[0] for p in history) / len(history)
    avg_y = sum(p[1] for p in history) / len(history)
    avg_z = sum(p[2] for p in history) / len(history)

    avg_center = (avg_x, avg_y, avg_z)

    # 看每一幀離平均中心多遠
    max_jump = 0.0

    for p in history:

        d = distance(p, avg_center)

        if d > max_jump:
            max_jump = d

    # 中心變動小於 3 cm 才算真正物品
    if max_jump <= MAX_CENTER_JUMP:
        return True

    return False


def get_mode(values):

    if len(values) == 0:
        return 0

    counter = Counter(values)

    return counter.most_common(1)[0][0]


def timer_callback(event):

    raw_count = 0

    valid_clusters = []

    for cluster_id in [1, 2, 3]:

        if cluster_is_stable(cluster_id):

            raw_count += 1
            valid_clusters.append(cluster_id)

    # ==============================
    # 再做一次時間投票
    # ==============================

    count_history.append(raw_count)

    stable_count = get_mode(count_history)

    occupied = stable_count > 0

    if occupied:
        status = "OCCUPIED"
    else:
        status = "EMPTY"

    occupied_pub.publish(occupied)
    count_pub.publish(stable_count)
    status_pub.publish(status)

    rospy.loginfo_throttle(
        1.0,
        "Shelf: %s | Objects: %d | Raw: %d | Valid clusters: %s",
        status,
        stable_count,
        raw_count,
        str(valid_clusters)
    )


if __name__ == "__main__":

    rospy.init_node("shelf_detector")

    occupied_pub = rospy.Publisher(
        "/shelf/occupied",
        Bool,
        queue_size=1
    )

    count_pub = rospy.Publisher(
        "/shelf/object_count",
        Int32,
        queue_size=1
    )

    status_pub = rospy.Publisher(
        "/shelf/status",
        String,
        queue_size=1
    )

    rospy.Subscriber(
        "/cluster_1_cloud",
        PointCloud2,
        cluster1_callback,
        queue_size=1
    )

    rospy.Subscriber(
        "/cluster_2_cloud",
        PointCloud2,
        cluster2_callback,
        queue_size=1
    )

    rospy.Subscriber(
        "/cluster_3_cloud",
        PointCloud2,
        cluster3_callback,
        queue_size=1
    )

    rospy.Timer(
        rospy.Duration(0.1),
        timer_callback
    )

    rospy.loginfo("Stable shelf detector started")

    rospy.spin()
