# Iterative Closest Point（ICP）匹配算法

## 算法功能简介

+ ICP（Iterative Closest Point，迭代最近点）算法是一种点集-点集的匹配方法，基于最小二乘法，计算一个匹配变换以使得点集与点集尽量重叠。
+ ICP算法的输入为两帧待匹配的点云，数据格式为[x, y, z]，即点云的三维坐标。
+ 重要的接口函数：

   + 【输入】`void pcl::IterativeClosestPoint::setInputCloud(const PointCloudSourceConstPtr& cloud)`

     设置源点云（被变换以进行匹配的点云），在匹配过程中不断迭代变换位置。需要的数据格式为[x, y, z]，即点云的三维坐标。

   + 【输入】`void pcl::IterativeClosestPoint::setInputTarget(const PointCloudTargetConstPtr& cloud)`

     设置目标点云（通常是地图点云），在匹配过程中保持不变。需要的数据格式为[x, y, z]，即点云的三维坐标。

   + 【输出】`void pcl::IterativeClosestPoint::align(PointCloudSource& output)`

     进行ICP匹配，参数返回匹配后的源点云。产生的数据格式为[x, y, z]，即点云的三维坐标。

     ![](https://github.com/TJ-IPLab/Lidar-related-algorithm/blob/main/img/%E8%BE%93%E5%85%A5%E8%BE%93%E5%87%BA.png)

   + 【可选输入】`void setMaximumIterations(int nr_iterations)`

     设置最大迭代次数。

   + 【可选输入】`void setMaxCorrespondenceDistance(double distance_threshold)`

     设置搜寻最近点时的搜寻范围半径。

   + 【可选输入】`void setTransformationEpsilon(double epsilon)`

     设置判断收敛的迭代步长阈值。

   + 【可选输入】`void setEuclideanFitnessEpsilon(double epsilon)`

     设置判断收敛的误差精度阈值。

   + 【可选输出】`double getFitnessScore(double max_range = std::numeric_limits<double>::max());`

     函数返回两帧点云匹配的均方误差值。

   + 【可选输出】`Matrix4 getFinalTransformation()`

     函数返回两帧点云匹配使用的4*4变换矩阵。

## 算法计算流程

![](https://github.com/TJ-IPLab/Lidar-related-algorithm/blob/main/img/%E5%9F%BA%E6%9C%AC%E6%B5%81%E7%A8%8B.png)

**todo：KD树的建立算法流程。**

其中，计算变换矩阵的具体数学推导过程如下。

> 关于矩阵求解数学推导：https://zhuanlan.zhihu.com/p/107218828

两组对应的点集:
![[公式]](https://www.zhihu.com/equation?tex=P+%3D+%5Cleft%5C%7Bp_1%2C+p_2%2C+...%2C+p_n+%5Cright%5C%7D++%5C%5C+Q+%3D+%5Cleft%5C%7B+q_1%2C+q_2%2C+...%2C+q_n+%5Cright%5C%7D++%5C%5C)

求欧式变换 ![[公式]](https://www.zhihu.com/equation?tex=R%2C+t) 使得：
![[公式]](https://www.zhihu.com/equation?tex=%5Cforall+i%2C+%5Cquad+++q_i+%3D+Rp_%7Bi%7D+%2B+t+%5C%5C)

ICP 算法基于最小二乘法进行迭代计算，使得误差平方和达到极小值：

![[公式]](https://www.zhihu.com/equation?tex=%5Cunderset%7BR%2C+t%7D%7B%5Coperatorname%7Bargmin%7D%7D+%5Csum_%7Bi%3D1%7D%5E%7Bn%7D%5Cleft%5C%7C%28Rp_i+%2B+t%29-q_i%5Cright%5C%7C%5E%7B2%7D+%5C%5C)

**（1）求解 translation**

![[公式]](https://www.zhihu.com/equation?tex=F%28%5Cmathbf%7Bt%7D%29%3D%5Csum_%7Bi%3D1%7D%5E%7Bn%7D+%5Cleft%5C%7C%5Cleft%28R+%5Cmathbf%7Bp%7D_%7Bi%7D%2B%5Cmathbf%7Bt%7D%5Cright%29-%5Cmathbf%7Bq%7D_%7Bi%7D%5Cright%5C%7C%5E%7B2%7D+%5C%5C)

![[公式]](https://www.zhihu.com/equation?tex=F%28%5Cmathbf%7Bt%7D%29) 对 ![[公式]](https://www.zhihu.com/equation?tex=t) 求偏导，可得：

![[公式]](https://www.zhihu.com/equation?tex=%5Cfrac%7B%5Cpartial+F%7D%7B%5Cpartial+%5Cmathbf%7Bt%7D%7D+%3D%5Csum_%7Bi%3D1%7D%5E%7Bn%7D+2+%5Cleft%28R+%5Cmathbf%7Bp%7D_%7Bi%7D%2B%5Cmathbf%7Bt%7D-%5Cmathbf%7Bq%7D_%7Bi%7D%5Cright%29%3D2+R%5Csum_%7Bi%3D1%7D%5E%7Bn%7D+%5Cmathbf%7Bp%7D_%7Bi%7D+%2B+2+%5Cmathbf%7Bt%7D+%5Ccdot+n-2+%5Csum_%7Bi%3D1%7D%5E%7Bn%7D++%5Cmathbf%7Bq%7D_%7Bi%7D+%5C%5C)

令 ![[公式]](https://www.zhihu.com/equation?tex=%5Cfrac%7B%5Cpartial+F%7D%7B%5Cpartial+%5Cmathbf%7Bt%7D%7D%3D0) ，求得：

![[公式]](https://www.zhihu.com/equation?tex=%5Cmathbf%7Bt%7D+%3D+%5Cfrac%7B1%7D%7Bn%7D%5Csum_%7Bi%3D1%7D%5E%7Bn%7D++%5Cmathbf%7Bq%7D_%7Bi%7D-R%5Cfrac%7B1%7D%7Bn%7D+%5Csum_%7Bi%3D1%7D%5E%7Bn%7D+%5Cmathbf%7Bp%7D_%7Bi%7D+%5C%5C)

定义质心：

![[公式]](https://www.zhihu.com/equation?tex=%5Cbar%7Bp%7D+%3D+%5Cfrac%7B1%7D%7Bn%7D%5Csum_%7Bi%3D1%7D%5E%7Bn%7D%7Bp_i%7D+%5C%5C+%5Cbar%7Bq%7D+%3D+%5Cfrac%7B1%7D%7Bn%7D%5Csum_%7Bi%3D1%7D%5E%7Bn%7D%7Bq_i%7D+)

因而，

![[公式]](https://www.zhihu.com/equation?tex=%5Cmathbf%7Bt%7D+%3D%5Cbar%7Bq%7D-+R%5Cbar%7Bp%7D+%5C%5C)

将 ![[公式]](https://www.zhihu.com/equation?tex=t) 代入 ![[公式]](https://www.zhihu.com/equation?tex=F%28%5Cmathbf%7Bt%7D%29) 可得：

![[公式]](https://www.zhihu.com/equation?tex=%5Cbegin%7Baligned%7D+%5Csum_%7Bi%3D1%7D%5E%7Bn%7D+%5Cleft%5C%7C%5Cleft%28R+%5Cmathbf%7Bp%7D_%7Bi%7D%2B%5Cmathbf%7Bt%7D%5Cright%29-%5Cmathbf%7Bq%7D_%7Bi%7D%5Cright%5C%7C%5E%7B2%7D+%26%3D%5Csum_%7Bi%3D1%7D%5E%7Bn%7D+%5Cleft%5C%7CR+%5Cmathbf%7Bp%7D_%7Bi%7D%2B%5Coverline%7B%5Cmathbf%7Bq%7D%7D-R+%5Coverline%7B%5Cmathbf%7Bp%7D%7D-%5Cmathbf%7Bq%7D_%7Bi%7D%5Cright%5C%7C%5E%7B2%7D%5C%5C+%26%3D%5Csum_%7Bi%3D1%7D%5E%7Bn%7D+%5Cleft%5C%7CR%5Cleft%28%5Cmathbf%7Bp%7D_%7Bi%7D-%5Coverline%7B%5Cmathbf%7Bp%7D%7D%5Cright%29-%5Cleft%28%5Cmathbf%7Bq%7D_%7Bi%7D-%5Coverline%7B%5Cmathbf%7Bq%7D%7D%5Cright%29%5Cright%5C%7C%5E%7B2%7D+%5Cend%7Baligned%7D+%5C%5C)

定义去质心坐标：

![[公式]](https://www.zhihu.com/equation?tex=x_i+%3D+%5Cmathbf%7Bp%7D_%7Bi%7D-%5Coverline%7B%5Cmathbf%7Bp%7D%7D+%5C%5C+y_i+%3D+%5Cmathbf%7Bq%7D_%7Bi%7D-%5Coverline%7B%5Cmathbf%7Bq%7D%7D+%5C%5C)

因此，目标函数变为：

![[公式]](https://www.zhihu.com/equation?tex=%5Cunderset%7BR%7D%7B%5Coperatorname%7Bargmin%7D%7D+%5Csum_%7Bi%3D1%7D%5E%7Bn%7D%5Cleft%5C%7CR+%5Cmathbf%7Bx%7D_%7Bi%7D-%5Cmathbf%7By%7D_%7Bi%7D%5Cright%5C%7C%5E%7B2%7D+%5C%5C)

**（2）求解 rotation**

![[公式]](https://www.zhihu.com/equation?tex=%5Cbegin%7Baligned%7D+%5Cleft%5C%7CR+%5Cmathbf%7Bx%7D_%7Bi%7D-%5Cmathbf%7By%7D_%7Bi%7D%5Cright%5C%7C%5E%7B2%7D+%26%3D%5Cleft%28R+%5Cmathbf%7Bx%7D_%7Bi%7D-%5Cmathbf%7By%7D_%7Bi%7D%5Cright%29%5E%7B%5Ctop%7D%5Cleft%28R+%5Cmathbf%7Bx%7D_%7Bi%7D-%5Cmathbf%7By%7D_%7Bi%7D%5Cright%29%5C%5C+%26%3D%5Cleft%28%5Cmathbf%7Bx%7D_%7Bi%7D%5E%7B%5Ctop%7D+R%5E%7B%5Ctop%7D-%5Cmathbf%7By%7D_%7Bi%7D%5E%7B%5Ctop%7D%5Cright%29%5Cleft%28R+%5Cmathbf%7Bx%7D_%7Bi%7D-%5Cmathbf%7By%7D_%7Bi%7D%5Cright%29%5C%5C+%26%3D%5Cmathbf%7Bx%7D_%7Bi%7D%5E%7B%5Ctop%7D+R%5E%7B%5Ctop%7D+R+%5Cmathbf%7Bx%7D_%7Bi%7D-%5Cmathbf%7By%7D_%7Bi%7D%5E%7B%5Ctop%7D+R+%5Cmathbf%7Bx%7D_%7Bi%7D-%5Cmathbf%7Bx%7D_%7Bi%7D%5E%7B%5Ctop%7D+R%5E%7B%5Ctop%7D+%5Cmathbf%7By%7D_%7Bi%7D%2B%5Cmathbf%7By%7D_%7Bi%7D%5E%7B%5Ctop%7D+%5Cmathbf%7By%7D_%7Bi%7D%5C%5C+%26%3D%5Cmathbf%7Bx%7D_%7Bi%7D%5E%7B%5Ctop%7D+%5Cmathbf%7Bx%7D_%7Bi%7D-%5Cmathbf%7By%7D_%7Bi%7D%5E%7B%5Ctop%7D+R+%5Cmathbf%7Bx%7D_%7Bi%7D-%5Cmathbf%7Bx%7D_%7Bi%7D%5E%7B%5Ctop%7D+R%5E%7B%5Ctop%7D+%5Cmathbf%7By%7D_%7Bi%7D%2B%5Cmathbf%7By%7D_%7Bi%7D%5E%7B%5Ctop%7D+%5Cmathbf%7By%7D_%7Bi%7D+%5Cend%7Baligned%7D+)

![[公式]](https://www.zhihu.com/equation?tex=%5Cmathbf%7Bx%7D_%7Bi%7D%5E%7B%5Ctop%7D+R%5E%7B%5Ctop%7D+%5Cmathbf%7By%7D_%7Bi%7D) 是标量，对于任意标量 ![[公式]](https://www.zhihu.com/equation?tex=a) ，都满足 ![[公式]](https://www.zhihu.com/equation?tex=a%3Da%5ET) ，因此，

![[公式]](https://www.zhihu.com/equation?tex=%5Cmathbf%7Bx%7D_%7Bi%7D%5E%7B%5Ctop%7D+R%5E%7B%5Ctop%7D+%5Cmathbf%7By%7D_%7Bi%7D%3D%5Cleft%28%5Cmathbf%7Bx%7D_%7Bi%7D%5E%7B%5Ctop%7D+R%5E%7B%5Ctop%7D+%5Cmathbf%7By%7D_%7Bi%7D%5Cright%29%5E%7B%5Ctop%7D%3D%5Cmathbf%7By%7D_%7Bi%7D%5E%7B%5Ctop%7D+R+%5Cmathbf%7Bx%7D_%7Bi%7D+%5C%5C)

![[公式]](https://www.zhihu.com/equation?tex=%5Cleft%5C%7CR+%5Cmathbf%7Bx%7D_%7Bi%7D-%5Cmathbf%7By%7D_%7Bi%7D%5Cright%5C%7C%5E%7B2%7D%3D%5Cmathbf%7Bx%7D_%7Bi%7D%5E%7B%5Ctop%7D+%5Cmathbf%7Bx%7D_%7Bi%7D-2+%5Cmathbf%7By%7D_%7Bi%7D%5E%7B%5Ctop%7D+R+%5Cmathbf%7Bx%7D_%7Bi%7D%2B%5Cmathbf%7By%7D_%7Bi%7D%5E%7B%5Ctop%7D+%5Cmathbf%7By%7D_%7Bi%7D+%5C%5C)

将其代入目标函数，可得：

![[公式]](https://www.zhihu.com/equation?tex=%5Cbegin%7Baligned%7D+%5Cunderset%7BR%7D%7B%5Coperatorname%7Bargmin%7D%7D+%5Csum_%7Bi%3D1%7D%5E%7Bn%7D%5Cleft%5C%7CR+%5Cmathbf%7Bx%7D_%7Bi%7D-%5Cmathbf%7By%7D_%7Bi%7D%5Cright%5C%7C%5E%7B2%7D+%26%3D%5Cunderset%7BR%7D%7B%5Coperatorname%7Bargmin%7D%7D+%5Csum_%7Bi%3D1%7D%5E%7Bn%7D+%5Cleft%28%5Cmathbf%7Bx%7D_%7Bi%7D%5E%7B%5Ctop%7D+%5Cmathbf%7Bx%7D_%7Bi%7D-2+%5Cmathbf%7By%7D_%7Bi%7D%5E%7B%5Ctop%7D+R+%5Cmathbf%7Bx%7D_%7Bi%7D%2B%5Cmathbf%7By%7D_%7Bi%7D%5E%7B%5Ctop%7D+%5Cmathbf%7By%7D_%7Bi%7D%5Cright%29%5C%5C+%26%3D%5Cunderset%7BR%7D%7B%5Coperatorname%7Bargmin%7D%7D%5Cleft%28%5Csum_%7Bi%3D1%7D%5E%7Bn%7D+%5Cmathbf%7Bx%7D_%7Bi%7D%5E%7B%5Ctop%7D+%5Cmathbf%7Bx%7D_%7Bi%7D-2+%5Csum_%7Bi%3D1%7D%5E%7Bn%7D++%5Cmathbf%7By%7D_%7Bi%7D%5E%7B%5Ctop%7D+R+%5Cmathbf%7Bx%7D_%7Bi%7D%2B%5Csum_%7Bi%3D1%7D%5E%7Bn%7D++%5Cmathbf%7By%7D_%7Bi%7D%5E%7B%5Ctop%7D+%5Cmathbf%7By%7D_%7Bi%7D%5Cright%29%5C%5C+%26%3D+%5Cunderset%7BR+%7D%7B%5Coperatorname%7Bargmin%7D%7D%5Cleft%28-2+%5Csum_%7Bi%3D1%7D%5E%7Bn%7D+%5Cmathbf%7By%7D_%7Bi%7D%5E%7B%5Ctop%7D+R+%5Cmathbf%7Bx%7D_%7Bi%7D%5Cright%29+%5Cend%7Baligned%7D)

因而，

![[公式]](https://www.zhihu.com/equation?tex=%5Cunderset%7BR+%7D%7B%5Coperatorname%7Bargmin%7D%7D%5Cleft%28-2+%5Csum_%7Bi%3D1%7D%5E%7Bn%7D+%5Cmathbf%7By%7D_%7Bi%7D%5E%7B%5Ctop%7D+R+%5Cmathbf%7Bx%7D_%7Bi%7D%5Cright%29%3D%5Cunderset%7BR%7D%7B%5Coperatorname%7Bargmax%7D%7D+%5Csum_%7Bi%3D1%7D%5E%7Bn%7D+%5Cmathbf%7By%7D_%7Bi%7D%5E%7B%5Ctop%7D+R+%5Cmathbf%7Bx%7D_%7Bi%7D+%5C%5C)

![img](https://pic4.zhimg.com/80/v2-09b0623b6c686ba810f114100575b6ff_1440w.jpg)

由上图可知，

![[公式]](https://www.zhihu.com/equation?tex=%5Csum_%7Bi%3D1%7D%5E%7Bn%7D++%5Cmathbf%7By%7D_%7Bi%7D%5E%7B%5Ctop%7D+R+%5Cmathbf%7Bx%7D_%7Bi%7D%3D%5Coperatorname%7Btr%7D%5Cleft%28Y%5E%7B%5Ctop%7D+R+X%5Cright%29+%3D%5Coperatorname%7Btr%7D%5Cleft%28R+XY%5E%7B%5Ctop%7D+%5Cright%29+%5C%5C)

其中， ![[公式]](https://www.zhihu.com/equation?tex=X) 和 ![[公式]](https://www.zhihu.com/equation?tex=Y) 为 ![[公式]](https://www.zhihu.com/equation?tex=3%5Ctimes+n) 维矩阵。

定义协方差矩阵 ![[公式]](https://www.zhihu.com/equation?tex=S+%3D+XY%5E%7B%5Ctop%7D) ，对 ![[公式]](https://www.zhihu.com/equation?tex=S) 做 **SVD 分解**：

![[公式]](https://www.zhihu.com/equation?tex=S+%3D+U+%5CSigma+V%5E%7B%5Ctop%7D%5C%5C)

因而，求解问题变为使下式最大化：

![[公式]](https://www.zhihu.com/equation?tex=tr%5Cleft%28R+X++Y%5E%7B%5Ctop%7D%5Cright%29%3Dtr%28R+S%29%3Dtr%5Cleft%28R+U+%5CSigma+V%5E%7B%5Ctop%7D%5Cright%29%3Dtr%5Cleft%28%5CSigma+V%5E%7B%5Ctop%7D+R+U%5Cright%29)

令 ![[公式]](https://www.zhihu.com/equation?tex=M+%3D+V%5E%7B%5Ctop%7DRU) ，由于满足MM<sup>T</sup> = E，故M是正交阵，其列向量 ![[公式]](https://www.zhihu.com/equation?tex=m_j) 是 orthonormal vectors，即 ![[公式]](https://www.zhihu.com/equation?tex=m_j%5E%7B%5Ctop%7Dm_j%3D1) 。因此， 对![[公式]](https://www.zhihu.com/equation?tex=M) 的所有元素都有 ![[公式]](https://www.zhihu.com/equation?tex=m_%7Bij%7D+%5Cleq+1)。

![[公式]](https://www.zhihu.com/equation?tex=%5Coperatorname%7Btr%7D%28%5CSigma+M%29%3D%5Cleft%28%5Cbegin%7Barray%7D%7Bcc%7D+%5Csigma_%7B1%7D+%26+%5C%5C+%26+%5Csigma_%7B2%7D+%5C%5C+%26%26+%5Cddots+%26+%5C%5C+%26%26+%26+%5Csigma_%7Bd%7D+%5Cend%7Barray%7D%5Cright%29+%5Cleft%28%5Cbegin%7Barray%7D%7Bcccc%7D+m_%7B11%7D+%26+m_%7B12%7D+%26+%5Cldots+%26+m_%7B1+d%7D+%5C%5C+m_%7B21%7D+%26+m_%7B22%7D+%26+%5Ccdots+%26+m_%7B2+d%7D+%5C%5C+%5Cvdots+%26+%5Cvdots+%26+%5Cvdots+%26+%5Cvdots+%5C%5C+m_%7Bd+1%7D+%26+m_%7Bd+2%7D+%26+%5Ccdots+%26+m_%7Bd+d%7D+%5Cend%7Barray%7D%5Cright%29%3D%5Csum_%7Bi%3D1%7D%5E%7Bd%7D+%5Csigma_%7Bi%7D+m_%7Bi+i%7D+%5Cleq+%5Csum_%7Bi%3D1%7D%5E%7Bd%7D+%5Csigma_%7Bi%7D)

当 ![[公式]](https://www.zhihu.com/equation?tex=m_%7Bii%7D%3D1) 时， ![[公式]](https://www.zhihu.com/equation?tex=%5Coperatorname%7Btr%7D%28%5CSigma+M%29) 最大； ![[公式]](https://www.zhihu.com/equation?tex=M) 又是正交阵，因此 ![[公式]](https://www.zhihu.com/equation?tex=M) 必为单位阵。

![[公式]](https://www.zhihu.com/equation?tex=I%3DM%3DV%5E%7B%5Ctop%7D+R+U+%5CRightarrow++R%3DV+U%5E%7B%5Ctop%7D++%5C%5C)

**（3）SVD计算方法**

![[公式]](https://www.zhihu.com/equation?tex=S+%3D+U+%5CSigma+V%5E%7B%5Ctop%7D%5C%5C)

1. 计算 SS<sup>T</sup> 和 S<sup>T</sup>S；
2. 分别计算 SS<sup>T</sup> 和 S<sup>T</sup>S 的特征向量及其特征值；
3. SS<sup>T</sup> 的特征向量组成 U；而 S<sup>T</sup>S 的特征向量组成 V；
4. 对 SS<sup>T</sup> 和 S<sup>T</sup>S 的非零特征值求平方根，对应上述特征向量的位置，填入 Σ 的对角元。

## 样例效果展示
白色代表目标点云（通常为地图点云）。

红色代表本次迭代前的源点云，绿线代表源点云及其在目标点云中找到的对应点。

蓝色代表本次迭代后的源点云，作为下次迭代前的输入。

![](https://github.com/TJ-IPLab/Lidar-related-algorithm/blob/main/img/icp.gif)