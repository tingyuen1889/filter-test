Prompt:
1

当前项目是一个对滤波器的仿真测试。
你要用python实现以下功能：


1.实时模拟一个一维上质点变加速运动的模型。该模型可视为离散线性时不变系统，状态方程及观测方程如下。

时间从0开始，每两个状态$x_{k}和x_{k+1}$相隔时间$t$，$x_{0}$的值设为$\begin{bmatrix}
0\\
0\\
\end{bmatrix}$ 。

### **状态方程:** $\boldsymbol{x}_k = \boldsymbol{A} \boldsymbol{x}_{k-1} + \boldsymbol{B} \boldsymbol{u}_{k} + \boldsymbol{w}_{k-1}$

$\boldsymbol{x}_k = \begin{bmatrix}
x\\
v\\
\end{bmatrix}$ 

$\boldsymbol{A} = \begin{bmatrix}
1&t\\
0&1\\
\end{bmatrix}$

$\boldsymbol{u}_k = \begin{bmatrix}
v\\
a\\
\end{bmatrix}$

$\boldsymbol{B} = \begin{bmatrix}
t&0\\
0&t\\
\end{bmatrix}$

$p(\boldsymbol{w}) \sim N(0, \boldsymbol{Q})$


即
$E(\boldsymbol{w} \boldsymbol{w}^T) = Q$

### **观测方程:** $\boldsymbol{z}_k = \boldsymbol{H} \boldsymbol{x}_k + \boldsymbol{v}_k$

$\boldsymbol{H} = \begin{bmatrix}
1&0\\
0&1\\
\end{bmatrix}$

$p(\boldsymbol{v}) \sim N(0, \boldsymbol{R})$


即
$E(\boldsymbol{v} \boldsymbol{v}^T) = R$

2.将质点的观测向量$\boldsymbol{z}_k$按照你自定义的简单方便的接口实时发布在一个文件中，使其能被/src中的滤波器接收。

3.按照你自定义的简单方便的接口实时接收另外一个文件中/src中4个滤波器实时预测的质点一定时间后的位置。

4.对质点实时位置，4个预测位置做可视化，并一个滑动条和输入框让用户实时调整质点加速度。

你可以写多个文件，利用一些库。你需要定义好文件接口并详细记录在README.md中，并在python代码中写好注释。

[\\]:(1. H不可逆，只给x,4.提供两个输入框让用户实时修改Q,R矩阵)

To do 1:

test simulator;

Prompt 2:

