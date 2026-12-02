# 背面剔除与屏幕坐标翻转诊断报告

- 仓库：`0318-tinyrenderer-3-b1227d51`（ssloy/tinyrenderer 教学渲染器快照，HEAD `97eb7a4`，分支 `task/318`，工作区源码未改动）
- 范围：三角形光栅化、屏幕坐标变换、背面剔除三者之间的**符号链路**，以及非对称视口下的典型错误与最小复现输入
- 日期：2026-12-02
- 结论性质：全部结论均可由仓库源码直接推导，并由 `diag/` 下的可重跑 harness 与未修改的发布二进制实测复核（证据汇总见 `diag/EVIDENCE.txt`）

---

## 0. 一句话结论

本仓库的背面剔除是在 **`Viewport` 变换之后、以 `screen = (sx, sy)` 且 **`sy` 轴向上为正** 的屏幕平面上，用三角形矩阵 `ABC` 的行列式符号完成的（[`our_gl.cpp:31-32`](our_gl.cpp#L31-L32)）：

```cpp
mat<3,3> ABC = {{ {screen[0].x, screen[0].y, 1.}, ... }};
if (ABC.det()<1) return; // backface culling + discarding triangles that cover less than a pixel
```

在这条链路里，**OBJ 绕序 → 几何法向 → `lookat` 保向基 → 透视除法（`w>0` 时保号）→ `Viewport` 的正 Y 缩放 → `ABC.det()` 符号**是一条符号一致的链：

> 对正常位于投影中心前方（三个 `clip.w > 0`）的三角形，
> `sign(ABC.det()) = sign( N·(eye − P0) )`，
> 其中 `N = cross(P1−P0, P2−P0)` 是按 OBJ 顶点顺序算出的几何法向。
> 因此 **`ABC.det() > 0`（屏幕 x 右、y 上平面内逆时针）= 正面 = 保留**；`det < 0` = 背面 = 剔除。

代码中**没有任何一处对屏幕 Y 做显式取负**。Y 方向由两个约定共同固定：

1. [`init_viewport`](our_gl.cpp#L19-L21) 的 Y 行是 `{0, h/2, 0, y+h/2}`——**正缩放**，`sy` 随 NDC 的 `y` 增大而增大（y-up）；
2. [`TGAImage::write_tga_file`](tgaimage.cpp#L105-L121) 默认 `vflip=true` 只把 TGA 描述符写成 `0x00`（**bottom-left origin**），并原样写出缓冲，**不翻转像素行**；而 [`TGAImage::set`](tgaimage.cpp#L180-L183) 的行索引 `y` 正好就是光栅化传入的 `screen.y`。

两者闭合后，缓冲第 0 行在查看器中位于画面底部，与 y-up 的 `screen.y` 一致（实测 `obj/floor.obj` 渲染出的地板位于画面下方，见 §4.3）。

**非对称视口下最容易出现的错误**：自定义 `init_viewport(x,y,w,h)` 时把 `(x,y)` 当成 y-down 图像的左上角，从而把 Viewport 的 Y 缩放改成负号（或在构造 `ABC` 前做 `y → H−1−y`、或把 TGA 改成 top-left 原点/额外垂直翻转）。这会让 `ABC.det()` 整体变号，[`our_gl.cpp:32`](our_gl.cpp#L32) 便会把**所有正面三角形当成背面剔除**。最小复现见 §5（同一正面三角形、同一 `800×200` 非对称矩形：标准矩阵 `det=+1.6e5`，`rasterize()` 实写 **80527** 像素；Y 取反矩阵 `det=−1.6e5`，实写 **0** 像素）。

---

## 1. 源码地图（实际位置与函数）

| 阶段 | 文件:行 | 函数/位置 | 关键内容 |
|---|---|---|---|
| OBJ 解析，绕序按文件顺序保留 | [`model.cpp:29-42`](model.cpp#L29-L42) | `Model::Model` | `f` 行逐三元组读入 `facet_vrt/facet_tex/facet_nrm`，`--f` 后 `push_back`，不重排 |
| OBJ UV 的 Y 约定翻转 | [`model.cpp:24-28`](model.cpp#L24-L28) | `Model::Model` | `tex.push_back({uv.x, 1-uv.y})` |
| 按面序取顶点 | [`model.cpp:63-65`](model.cpp#L63-L65) | `Model::vert(iface,nthvert)` | `verts[facet_vrt[iface*3+nthvert]]` |
| 叉积（右手系） | [`geometry.h:83-85`](geometry.h#L83-L85) | `cross` | `cross(v1,v2)` 标准分量式 |
| 行列式 / 余子式 / 逆转置 | [`geometry.h:95-111`](geometry.h#L95-L111)、[`174-180`](geometry.h#L174-L180) | `mat::det / cofactor / invert_transpose` | `invert_transpose()` 实际返回 `M^{-T}` |
| 矩阵乘向量（列向量约定） | [`geometry.h:129-133`](geometry.h#L129-L133) | `operator*(mat,vec)` | `ret[i] = lhs[i] * rhs`（行内积） |
| 相机基与 ModelView | [`our_gl.cpp:7-13`](our_gl.cpp#L7-L13) | `lookat` | `n=normalize(eye-center)`；`l=cross(up,n)`；`m=cross(n,l)`；`ModelView = B * T(-center)` |
| 透视矩阵 | [`our_gl.cpp:15-17`](our_gl.cpp#L15-L17) | `init_perspective` | 第 4 行 `{0,0,-1/f,1}`，故 `clip.w = 1 - z_eye/f` |
| 视口矩阵（**Y 方向决定点**） | [`our_gl.cpp:19-21`](our_gl.cpp#L19-L21) | `init_viewport` | `sx=w/2·ndc.x + x+w/2`；`sy=h/2·ndc.y + y+h/2` |
| NDC 与屏幕坐标 | [`our_gl.cpp:28-29`](our_gl.cpp#L28-L29) | `rasterize` 开头 | `ndc = clip/clip.w`；`screen = (Viewport*ndc).xy()` |
| **背面剔除谓词** | [`our_gl.cpp:31-32`](our_gl.cpp#L31-L32) | `rasterize` | 构造 `ABC`（行=齐次屏幕点）；`if (ABC.det()<1) return;` |
| 包围盒与屏幕/缓冲裁剪 | [`our_gl.cpp:34-38`](our_gl.cpp#L34-L38) | `rasterize` | bbox 用 `minmax`；循环 clamp 到帧缓冲宽高 |
| 重心坐标 | [`our_gl.cpp:39-42`](our_gl.cpp#L39-L42) | `rasterize` | `ABC.invert_transpose() * (x,y,1)`；负分量剔除 |
| 深度与写帧缓冲 | [`our_gl.cpp:43-49`](our_gl.cpp#L43-L49) | `rasterize` | `zbuffer[x+y*width]`；`framebuffer.set(x,y,color)` |
| 主程序相机/视口实参 | [`main.cpp:53-64`](main.cpp#L53-L64) | `main` | 800×800；`eye{-1,0,2}`；`center{0,0,0}`；`up{0,1,0}`；`init_viewport(50,50,700,700)` |
| 顶点变换与 clip 装配 | [`main.cpp:18-24`](main.cpp#L18-L24)、[`69-74`](main.cpp#L69-L74) | `PhongShader::vertex` / `main` | `ModelView*model.vert` → `Perspective*` 得 clip；三面装配成 `Triangle clip` |
| 帧缓冲像素索引 | [`tgaimage.cpp:172-183`](tgaimage.cpp#L172-L183) | `TGAImage::get/set` | `data.data()+(x+y*w)*bpp` |
| TGA 写出与原点描述符 | [`tgaimage.cpp:105-121`](tgaimage.cpp#L105-L121) | `TGAImage::write_tga_file` | `imagedescriptor = vflip ? 0x00 : 0x20`；数据按线性序写出 |
| TGA 读取时的 Y 翻转 | [`tgaimage.cpp:48-49`](tgaimage.cpp#L48-L49)、[`192-197`](tgaimage.cpp#L192-L197) | `read_tga_file / flip_vertically` | 描述符 bit5 为 0（bottom-left）则上下交换行 |
| 写出调用（默认 `vflip=true`） | [`main.cpp:77`](main.cpp#L77)、[`tgaimage.h:35`](tgaimage.h#L35) | `main` / 声明 | `write_tga_file("framebuffer.tga")` |

`Triangle` 类型就是 `vec4[3]`（[`our_gl.h:16`](our_gl.h#L16)），即三个**有序**顶点；顺序完全来自 OBJ 的 `f` 行。

---

## 2. 绕序、Y 轴翻转与朝向判定的符号关系（逐阶段推导）

### 2.1 绕序的唯一来源：OBJ `f` 行顺序

[`Model::Model`](model.cpp#L29-L42) 对每个 `f` 行按 `f/t/n` 三元组循环解析，并把顶点索引按出现顺序压入 `facet_vrt`：

```cpp
// model.cpp:32-35
while (iss >> f >> trash >> t >> trash >> n) {
    facet_vrt.push_back(--f);
    facet_tex.push_back(--t);
    facet_nrm.push_back(--n);
    cnt++;
}
```

[`Model::vert(iface,nthvert)`](model.cpp#L63-L65) 直接取 `facet_vrt[iface*3+nthvert]`。**整条渲染链没有任何一步反转顶点顺序**（着色器、`rasterize` 都按 `[0],[1],[2]` 使用）。

OBJ 的绕序约定是：从面的几何法向所指的一侧看，顶点按逆时针排列（右手定则）。仓库自带的 [`obj/floor.obj`](obj/floor.obj) 是可直接复核的样本：

```text
1  v -1 -1 -1        2  v  1 -1 -1
3  v  1 -1  1        4  v -1 -1  1
11 vn 0 1 0
13 f 3/3/1 2/2/1 1/1/1      # 面0: v3 -> v2 -> v1
14 f 4/4/1 3/3/1 1/1/1      # 面1: v4 -> v3 -> v1
```

对第 13 行，按文件顺序取 `P0=v3=(1,-1,1)`、`P1=v2=(1,-1,-1)`、`P2=v1=(-1,-1,-1)`，用 [`cross`](geometry.h#L83-L85)：

```
e1 = P1-P0 = (0,0,-2)
e2 = P2-P0 = (-2,0,-2)
N  = cross(e1,e2) = (0·(-2) − (-2)·0,  (-2)·(-2) − 0·(-2),  0·0 − 0·(-2))
   = (0, 4, 0)
```

与 OBJ 声明的 `vn 0 1 0`（[`obj/floor.obj:11`](obj/floor.obj#L11)）同向。harness 用仓库真实 `Model` 类加载该文件，实测两面的模型空间叉积均为 `(0,4,0)`（日志 `diag/sign_chain_output.txt` A 节）。这一步确立了"**文件绕序 ↔ 几何法向**"的符号基准。

### 2.2 `lookat`：一个保向的右手基，且 eye 空间 +z 指向眼睛

[`lookat`](our_gl.cpp#L7-L13)：

```cpp
vec3 n = normalized(eye-center);          // 从 target 指向 camera
vec3 l = normalized(cross(up,n));        // 相机右
vec3 m = normalized(cross(n, l));        // 相机上
ModelView = B * T(-center);              // B 的三行是 l,m,n
```

其中 `B` 的上 3×3 行为 `l, m, n`。由构造：

- `m = n × l`；
- `l × m = l × (n × l) = n(l·l) − l(l·n) = n`（`l⊥n` 且均单位化）。

所以 `(l, m, n)` 是**右手正交基**，基矩阵行列式为 `+1`，`ModelView` 是"平移 + 保向旋转"，不会翻转任何三角形的绕序符号。

两个容易搞错的语义点：

1. **eye 坐标的 +z 朝向眼睛，而不是视线方向。** 该矩阵先把 `center` 平移到原点，再以 `n`（`eye−center` 方向）为第三行。于是：
   - `center` → eye 坐标 `(0,0,0)`；
   - `eye` → eye 坐标 `(0,0,d)`，其中 `d = norm(eye-center)`。
   - 相机在 eye 空间位于 `+z` 一侧，视线沿 **−z**。这与"相机固定在原点、朝 −z 看"的常见 OpenGL 写法不同，但与本仓库的 `Perspective` 是配套的（见 2.3）。
2. [`main.cpp:61`](main.cpp#L61) 传入的 `f` 正是 `norm(eye-center)`，即 `f = d`（生产配置 `eye=(-1,0,2)` 时 `f=√5≈2.2361`）。

以最简相机 `eye=(0,0,3), center=(0,0,0), up=(0,1,0)` 代入，有 `n=(0,0,1)`、`l=(1,0,0)`、`m=(0,1,0)`，`ModelView` 就是单位阵——这是 §4 边界推导使用的标准情形。

### 2.3 `Perspective` 与 `clip.w`：投影中心恰好在眼睛

[`init_perspective`](our_gl.cpp#L15-L17) 生成：

```
Perspective = | 1 0 0 0 |
              | 0 1 0 0 |
              | 0 0 1 0 |
              | 0 0 -1/f 1 |
```

对 eye 坐标点 `P=(x,y,z,1)`，经 [`mat*vec`](geometry.h#L129-L133)：

```
clip.xyz = (x, y, z)
clip.w   = 1 − z/f
```

`clip.w = 0` 的平面是 `z = f`，而眼睛在 eye 坐标中正好是 `C=(0,0,f)`。所以这个"透视矩阵"的齐次除法 [`ndc = clip/clip.w`](our_gl.cpp:28) 等价于**从眼睛 C 向过原点（look-at 中心）、垂直于视轴的 `z=0` 平面作中心投影**：射线 `C + t(P−C)` 与 `z=0` 交于 `t = 1/(1−z/f) = 1/w`，交点的 x/y 正是 `x/w、y/w`。

本渲染器**没有近裁剪、远裁剪或 `w` 符号处理**——[`rasterize`](our_gl.cpp#L27-L51) 直接做除法与插值。这是 §4.4 边界反例的根源。

### 2.4 `Viewport`：整条链路上唯一的屏幕 Y 方向来源

[`init_viewport(x,y,w,h)`](our_gl.cpp#L19-L21)：

```cpp
Viewport = | w/2   0    0   x + w/2 |
           |  0   h/2   0   y + h/2 |
           |  0    0    1      0    |
           |  0    0    0      1    |
```

作用于 NDC（[`our_gl.cpp:29`](our_gl.cpp#L29)）：

```
sx = (w/2)·ndc.x + (x + w/2)
sy = (h/2)·ndc.y + (y + h/2)
```

因此 `ndc ∈ [-1,1]` 映射到 `sx ∈ [x, x+w]`、`sy ∈ [y, y+h]`，且 **`sy` 随 `ndc.y` 单调增大**：这是 **x 向右、y 向上** 的数学/窗口坐标（与 `glViewport` 中 `(x,y)` 为视口左下角的语义一致），**不是**图像数组那种"行号自上而下"的 y-down 坐标。

对绕序符号而言，平移项 `(x+w/2, y+h/2)` 不影响行列式，正缩放只乘一个正因子。令 `a=w/2>0, b=h/2>0, cx=x+w/2, cy=y+h/2`，则

```
ABC_screen = ABC_ndc · | a 0 0 |
                       | 0 b 0 |
                       | cx cy 1 |
⇒ det(ABC_screen) = a·b·det(ABC_ndc) = (w·h/4)·det(ABC_ndc)
```

所以：

- 改变视口原点 `(x,y)`：**只平移，不改符号**；
- 非方形 `w≠h`（非对称视口）：只改变 det 的**量级**（各向异性缩放），**不改符号**；
- 只有把 Y 缩放系数 `+h/2` 改成负值（即引入一次 Y 反射），det 才会变号。

[`main.cpp:62`](main.cpp#L62) 的实际调用是 `init_viewport(width/16, height/16, width*7/8, height*7/8)`，在 `800×800` 画布上为 `(x,y,w,h)=(50,50,700,700)`——四周等距的**对称**视口。这正是默认路径下 Y 约定错误不会被开发者主动触发的原因。

### 2.5 `ABC.det()`：屏幕有向二倍面积，就是朝向判定

[`our_gl.cpp:31`](our_gl.cpp#L31) 把三个屏幕点作为矩阵的**行**（注意本仓库 `mat` 按行存储、按行构造）：

```
ABC = | sx0 sy0 1 |
      | sx1 sy1 1 |
      | sx2 sy2 1 |
```

按第一行展开（或用 [`mat::det`](geometry.h#L95-L97) → [`dt<3>::det`](geometry.h#L174-L180)）：

```
det(ABC)
  = sx0·(sy1−sy2) − sy0·(sx1−sx2) + (sx1·sy2 − sx2·sy1)
  = (sx1−sx0)·(sy2−sy0) − (sy1−sy0)·(sx2−sx0)
  = ((s1−s0) × (s2−s0))_z
```

即屏幕平面内的**有向二倍面积**。在 x-right / y-up 平面中：

| `det(ABC)` 符号 | 顶点 `0→1→2` 的屏幕绕序 | 本仓库判定 |
|---|---|---|
| `> 1` | 逆时针 CCW | 正面，放行 |
| `= 1` | 边界（二倍面积恰为 1 px²） | 放行（谓词是严格 `<1`） |
| `0 ≤ det < 1` | 退化或亚像素面积 | 第 32 行 `return` 丢弃 |
| `< 0` | 顺时针 CW | 背面，剔除 |

所以 [`our_gl.cpp:32`](our_gl.cpp#L32) 的 `if (ABC.det()<1) return;` **一条语句同时做了两件事**：背面剔除（`det<0`）和亚像素/退化三角形丢弃（`0≤det<1`）。阈值 `1` 的单位是**屏幕像素²**（因为 det 是二倍面积、坐标是像素），这一点在 §5.3 会成为非对称/小视口下的第二个坑。

该判定与随后的重心坐标测试同源、互相一致。[`our_gl.cpp:39`](our_gl.cpp#L39)：

```cpp
vec3 bc_screen = ABC.invert_transpose() * vec3{x,y,1.};
```

[`mat::invert_transpose`](geometry.h#L106-L111) 用余子式矩阵除以 `det`，返回的是 `M^{-T}`（源码注释 "transpose to ease determinant computation"）。因此上式解的是 `ABC^T · bc = (x,y,1)`，即像素关于三角形的重心坐标。只有当 `det(ABC)>0`（已被第 32 行放行）且像素在三角形内时，三个分量才同时 `≥0`；[`our_gl.cpp:42`](our_gl.cpp#L42) 再以严格 `<0` 排除外部像素（边界上等于 0 仍接受）。

### 2.6 完整符号恒等式：从 OBJ 绕序到剔除结果

把上面各阶段串成一个可推导的等式。设某三角形在 eye 坐标中三顶点为 `P_i=(x_i,y_i,z_i)`（[`PhongShader::vertex`](main.cpp#L21-L23) 中 `tri[vert]=ModelView*model.vert`，再 `Perspective*` 得 clip），有序几何法向为

```
N_e = cross(P1−P0, P2−P0)
```

（`ModelView` 的旋转部分保向，所以 `N_e` 就是模型空间 `N` 经同一旋转后的向量。）投影中心 `C=(0,0,f)`，`w_i = clip[i].w = 1 − z_i/f`。NDC 行列式为

```
D_ndc = det | x0/w0  y0/w0  1 |
            | x1/w1  y1/w1  1 |
            | x2/w2  y2/w2  1 |
```

把第 `i` 行乘以 `w_i`，记 `W = w0·w1·w2`：

```
W·D_ndc = D_num = det | x0 y0 w0 |
                      | x1 y1 w1 |
                      | x2 y2 w2 |
```

利用 `w_i = 1 − z_i/f` 对第三列做线性拆分：

```
D_num = det[X, Y, 1] − (1/f)·det[X, Y, Z]
```

其中

- `det[X,Y,1] = ((P1−P0)×(P2−P0))·e_z = N_e·e_z`（eye 坐标中 `e_z=(0,0,1)` 就是基 `n` 方向）；
- 对行点矩阵 `det[X,Y,Z] = det[P0; P1; P2] = P0·((P1−P0)×(P2−P0)) = P0·N_e`（第 1 行减去第 0 行不改变行列式）。

因此

```
D_num = N_e·e_z − (1/f)(P0·N_e)
      = (1/f)·N_e·(f·e_z − P0)
      = (1/f)·N_e·(C − P0)
```

结合 §2.4 的 Viewport 正因子，得到**整条链路的核心符号关系**：

```
┌──────────────────────────────────────────────────────────────────────┐
│ sign( det(ABC_screen) )                                               │
│   = sign( N_e · (C − P0) ) · sign( w0·w1·w2 ) · (+1)                │
│                                                                      │
│  其中 N_e = cross(P1−P0, P2−P0) 按 OBJ 顶点顺序构造                   │
│       C = 投影中心 = 世界坐标中的 eye（ModelView 把 eye 映到 (0,0,f)） │
│       w_i = 1 − z_eye_i / f                                          │
└──────────────────────────────────────────────────────────────────────┘
```

在正常渲染区域三个 `w_i > 0`（三角形位于投影中心之前），于是：

```
sign(det(ABC_screen)) = sign( N · (eye − P0) )
```

即：**OBJ 顺序对应的几何正面朝向相机 ⇔ 屏幕 `ABC.det()>0` ⇔ 通过 [`our_gl.cpp:32`](our_gl.cpp#L32) 的剔除**。harness B 节对标准三角形数值验证了该恒等式（`sign match: YES`）；A 节对真实 `floor.obj` 两面得到 `N·(eye−P0)=+4`、`det=+1.4267e5 / +5.7066e5`，全部 KEPT。

> 注意：不能用 `N·(eye−center)` 代替 `N·(eye−P0)`。生产相机的视线水平（`eye.y=center.y=0`），而地板法向是 `+Y`，所以 `N·(eye−center)=0`；但地板顶点在 `y=-1`，`N·(eye−P0)=+4>0`，判定为正面。harness 初版曾打印前者得到 0，已在 `diag/diag_report.cpp` A 节修正为后者。

### 2.7 Y 翻转的"闭环"：帧缓冲索引与 TGA 原点声明

剔除只依赖 Viewport 输出的 `screen`，与图像文件格式无关；但"屏幕上看到的方向"取决于光栅化写缓冲和 TGA 编码如何约定 Y。本仓库的闭环如下：

1. **写缓冲用 `screen.y` 当行号。** 光栅化循环变量 `y` 就是 `screen` 空间的整数像素（[`our_gl.cpp:38`](our_gl.cpp#L38)），深度缓冲索引 `zbuffer[x+y*framebuffer.width()]`（[`our_gl.cpp:44`](our_gl.cpp#L44)、[`47`](our_gl.cpp#L47)），颜色写入 `framebuffer.set(x,y,color)`（[`our_gl.cpp:48`](our_gl.cpp#L48)）。
2. **`TGAImage::set/get` 的线性索引是 `(x + y*w)*bpp`**（[`tgaimage.cpp:175`](tgaimage.cpp#L175)、[`182`](tgaimage.cpp#L182)）。所以缓冲数组的第 `y` 行正好存放 `screen.y=y` 的像素——即 y-up 坐标。
3. **写出时不翻数据，只声明原点。** [`main.cpp:77`](main.cpp#L77) 调用 `write_tga_file("framebuffer.tga")`，使用头文件默认参 `vflip=true`（[`tgaimage.h:35`](tgaimage.h#L35)）。[`write_tga_file`](tgaimage.cpp#L105-L137) 对原始数据 `out.write(data.data(), w*h*bpp)`（[`tgaimage.cpp:124`](tgaimage.cpp#L124)）或按线性像素序 RLE（[`unload_rle_data`](tgaimage.cpp#L139-L170)），**没有任何行逆序**；唯一与翻转有关的是 [`tgaimage.cpp:120`](tgaimage.cpp#L120)：

   ```cpp
   header.imagedescriptor = vflip ? 0x00 : 0x20; // top-left or bottom-left origin
   ```

   TGA 描述符 bit 5（`0x20`）为 0 表示**首像素位于左下角（bottom-left origin）**。默认 `vflip=true` → `0x00`，于是缓冲第 0 行被合规查看器显示在图像底部——与 `screen.y` 的 y-up 语义完全一致。参数名 `vflip` 在这里是"按 bottom-left 约定写出"的意思，**并不执行垂直翻转**。

实测复核：`diag/run_floor/framebuffer.tga` 文件头为 `descriptor=0x00`、`800×800/24bpp`；非背景像素的缓冲行包围盒为 `y∈[0,181]`（`python3 -I diag/analyze_tga.py ... --map`），按查看器方向绘制的 ASCII 图中，地板梯形出现在**画面底部**且近边更宽——与 `obj/floor.obj` 位于世界 `y=-1`（视轴下方）的几何事实一致。

**纹理侧的同族 Y 约定**（不参与剔除，仅说明仓库内 Y 符号是成体系的）：读入 TGA 时若描述符 bit5 为 0（bottom-left），[`tgaimage.cpp:48-49`](tgaimage.cpp#L48-L49) 调用 [`flip_vertically`](tgaimage.cpp#L192-L197) 把行交换成"首行=图像顶部"的内部约定；同时 OBJ 的 `vt` 在 [`model.cpp:28`](model.cpp#L28) 被存为 `{uv.x, 1-uv.y}`，以补偿 OBJ 纹理 V 轴与 TGA 行序的原点差异。所附 `obj/floor_diffuse.tga`（descriptor `0x08`）、`obj/floor_nm_tangent.tga`（`0x00`）、`obj/grid.tga`（`0x00`）均为 bottom-left 原点。

---

## 3. 符号关系与判定状态总表

### 3.1 同一条三角形在各阶段的符号传递（正常 `w>0`）

| 阶段 / 操作 | 位置 | 对绕序符号的影响 | 正面（OBJ 顺序朝向眼睛）的符号 |
|---|---|---|---|
| OBJ `f` 行顺序 | [`model.cpp:32-35`](model.cpp#L32-L35) | 基准 | 从 `N` 侧看 CCW，`N·(eye−P0)>0` |
| `cross` 构造法向 | [`geometry.h:83-85`](geometry.h#L83-L85) | 右手系 | `N=cross(e1,e2)` 与声明 `vn` 同向（floor 实测 `+Y`） |
| `lookat` 基变换 | [`our_gl.cpp:7-13`](our_gl.cpp#L7-L13) | 保向旋转，det=+1 | eye 平面有向面积 `= N_e·e_z >0` |
| `Perspective` + 除法 | [`our_gl.cpp:16`](our_gl.cpp#L16)、[`28`](our_gl.cpp#L28) | `w>0` 时保号；`w` 异号则反号 | `sign(D_ndc)=sign(N·(C−P0)/(w0w1w2))` |
| `Viewport`（`+h/2`） | [`our_gl.cpp:20`](our_gl.cpp#L20)、[`29`](our_gl.cpp#L29) | 平移无影响；正缩放乘 `wh/4>0` | `det(ABC)>0`（量级随视口尺寸） |
| 剔除谓词 | [`our_gl.cpp:32`](our_gl.cpp#L32) | — | `det>=1` → KEPT |
| 重心/像素测试 | [`our_gl.cpp:39-42`](our_gl.cpp#L39-L42) | 同一 `ABC`，符号一致 | 内部像素 `bc≥0` |
| 写缓冲 + TGA 声明 | [`tgaimage.cpp:182`](tgaimage.cpp#L182)、[`120`](tgaimage.cpp#L120) | 不再改变绕序；只决定显示朝向 | bottom-left 声明使 y-up 坐标正确显示 |

### 3.2 剔除谓词的状态转移（`d = ABC.det()`）

| 输入边界（屏幕像素坐标） | `d` 实测 | `d < 1` | 结果 | 含义 |
|---|---|---|---|---|
| `(0,0),(1,0),(0,1)` | `+1.000000` | false | **KEPT** | 阈值边界，严格小于才剔除 |
| `(0,0),(1,0),(0,0.5)` | `+0.500000` | true | CULLED | 正面但二倍面积仅 0.5 px²，亚像素丢弃 |
| `(0,0),(1,0),(0,-1)` | `-1.000000` | true | CULLED | 背面边界 |
| `(100,100),(200,100),(100,200)` | `+10000` | false | KEPT | y-up 内 CCW 正面 |
| `(100,100),(100,200),(200,100)` | `-10000` | true | CULLED | y-up 内 CW 背面 |

以上五行由 `diag/diag_report.cpp` C 节用仓库自身的 `mat<3,3>::det()` 逐字构造输出（见 `diag/sign_chain_output.txt`）。

### 3.3 约定被破坏时的符号翻转表

| 改动 | `ABC.det` 符号 | [`our_gl.cpp:32`](our_gl.cpp#L32) 的行为 | 画面表现 |
|---|---|---|---|
| 仓库默认（`+h/2` + descriptor `0x00`） | 正面 `+` | 正面保留、背面剔除 | 方向正确（floor 在下） |
| Viewport Y 缩放取负（"y-down 修正"） | 正面变 `−` | **正面全被剔除**（harness D2：0 像素） | 模型消失/只剩反向绕序面 |
| 构造 ABC 前做 `sy ← H−1−sy` | 同上，变号 | 同上 | 同上 |
| 仅把 TGA 改成 `vflip=false`（descriptor `0x20`）不翻数据 | 不变 | 剔除不变 | 图像上下镜像 |
| 写出前额外 `flip_vertically()` 但保留 `0x00` 声明 | 不变 | 剔除不变 | 显示上下镜像且原点声明与数据矛盾 |
| 三角形有顶点 `w≤0`（越过投影中心） | 投影绕序相对几何朝向反号 | 可能误剔正面（harness E：`det=−4.9e5`） | 无近裁剪时投影爆炸/插值错误 |

---

## 4. 可复核的边界例子与实测证据

所有实验产物在 `diag/` 目录；完整输出见 [`diag/sign_chain_output.txt`](diag/sign_chain_output.txt) 与汇总 [`diag/EVIDENCE.txt`](diag/EVIDENCE.txt)。

### 4.1 OBJ 级最小 A/B：未修改的发布二进制

新增两个仅含一个三角形的 OBJ（无纹理文件，纹理加载失败被构造函数优雅跳过，不影响光栅化与剔除）：

- [`diag/min_front.obj`](diag/min_front.obj)：顶点 `v1=(-1,-1,0)`、`v2=(1,-1,0)`、`v3=(-1,1,0)`，面行 `f 1/1/1 2/2/1 3/3/1`，几何法向 `+Z`；对生产相机 `eye=(-1,0,2)`，`N·(eye−P0)=2>0`（正面）。
- [`diag/min_back.obj`](diag/min_back.obj)：同三顶点，面行改为 `f 1/1/1 3/3/1 2/2/1`（交换后两个顶点），几何法向 `−Z`（背面）。

用仓库 CMake 构建出的**未修改**二进制分别运行（输出 TGA 已另存）：

```sh
cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
./build/tinyrenderer diag/min_front.obj   # -> framebuffer.tga，另存 diag/out_min_front.tga
./build/tinyrenderer diag/min_back.obj   # -> framebuffer.tga，另存 diag/out_min_back.tga
python3 -I diag/analyze_tga.py diag/out_min_front.tga
python3 -I diag/analyze_tga.py diag/out_min_back.tga
```

实测（`diag/run_front.log`、`diag/run_back.log`、`diag/EVIDENCE.txt`）：

| 输入 | 非背景像素数 | 缓冲行/列包围盒 | 结论 |
|---|---|---|---|
| `min_front.obj`（CCW 正面） | **281777** | `x∈[9,660]，y∈[0,799]` | 三角形通过剔除并光栅化 |
| `min_back.obj`（反绕序） | **0** | 无像素 | 在 [`our_gl.cpp:32`](our_gl.cpp#L32) 被整面剔除 |

正面例的包围盒跨满 `y∈[0,799]` 并非异常：生产相机相对该三角形是斜置的（`ModelView` 非单位阵），按 §2 公式手算三个屏幕点约为 `(8.7,-37.5)`、`(660.7,108.3)`、`(8.7,837.5)`，三角形上下越出 800 画布，循环被 [`our_gl.cpp:37-38`](our_gl.cpp#L37-L38) clamp，与分析器测得的 `x∈[9,660]、y∈[0,799]` 完全吻合。这个 A/B 对是"绕序决定剔除"最直接、零代码改动的复核输入。

### 4.2 符号链 harness：调用仓库真实函数

[`diag/diag_report.cpp`](diag/diag_report.cpp) 直接 `#include "our_gl.h"/"model.h"`，编译链接仓库自己的 `our_gl.cpp model.cpp tgaimage.cpp`，调用真实的 `lookat/init_perspective/init_viewport/rasterize` 与全局矩阵，逐阶段打印 §2 的所有量：

```sh
g++ -std=c++20 -O2 -Wall -I. \
    diag/diag_report.cpp our_gl.cpp model.cpp tgaimage.cpp \
    -o diag/diag_report
./diag/diag_report | tee diag/sign_chain_output.txt
```

关键实测摘录：

- **B 节标准相机 `eye=(0,0,3), f=3, viewport(50,50,700,700)`**
  - 正面序 `(-1,-1,0),(1,-1,0),(-1,1,0)` → 屏幕 `(50,50),(750,50),(50,750)`，`det=4.9000e+05`，KEPT；`N·(C−P0)=+12`，`w0w1w2=1`，符号恒等式 `sign match: YES`。
  - 反序 → 屏幕 `(50,50),(50,750),(750,50)`，`det=−4.9000e+05`，CULLED；`N·(C−P0)=−12`，`sign match: YES`。
  - 手算核对：`det = 700·700 = 490000`（直角三角形有向二倍面积），与 `a·b·4 = 350·350·4` 一致。
- **A 节真实 `obj/floor.obj` + 生产相机/视口**：两面 `det=1.4267e+05 / 5.7066e+05`，均 KEPT；`N=(0,4,0)`，`N·(eye−P0)=+4`（两面相同）；各顶点 `clip.w` 在 `0.4～1.6` 之间，全部为正。
- **C 节边界谓词**：见 §3.2 表。
- **D 节非对称视口**：见 §5.2。
- **E 节跨投影中心边界**：见 §5.3。

### 4.3 真实模型端到端：地板渲染方向

```sh
mkdir -p diag/run_floor && cp obj/floor.obj obj/floor_*.tga diag/run_floor/
(cd diag/run_floor && ../../build/tinyrenderer floor.obj)
python3 -I diag/analyze_tga.py diag/run_floor/framebuffer.tga --map
```

结果：`800×800`、descriptor `0x00`（bottom-left），非背景像素 105568，缓冲行 `y∈[0,181]`；查看器方向 ASCII 图中地板为画面底部的梯形、近大远小，方向与 `y=-1` 的地板几何一致。这验证了 §2.7 的 Y 闭环在真实模型+纹理+着色路径上成立。

---

## 5. 非对称视口下最容易出现的错误与最小复现

### 5.1 错误机理：`(x,y)` 的原点语义被按 y-down 理解

[`init_viewport(x,y,w,h)`](our_gl.cpp#L19-L21) 的公式里，Y 行常数项是 `y + h/2`、缩放系数是 **`+h/2`**。在本仓库的 y-up 约定下，这表示 `(x,y)` 是视口矩形的**左下角**，`y+h` 是上边。

但绝大多数 2D 图像/UI 习惯（以及 [`TGAImage::set(x,y)`](tgaimage.cpp#L180-L183) 的数组行号直觉）把 `(x,y)` 当作**左上角**、像素行向下增长。当开发者为非对称视口（信箱条带、分屏、小窗、非方形分辨率、局部渲染区域）重写视口映射时，最常见的"修正"是把 Y 行改成负缩放：

```cpp
// 错误的“y-down 适配”：把 ndc.y=+1（画面上方）映到较小的行号 y
Viewport = {{{w/2., 0, 0, x+w/2.},
             {0, -h/2., 0, y+h/2.},   // 仅这里的符号被翻转
             {0,0,1,0}, {0,0,0,1}}};
```

注意常数项形式仍是 `y+h/2`——变化的只是 `h/2` 的符号以及 `y` 的语义（底边 ↔ 顶边）。这等价于在屏幕平面上施加了一次关于 X 轴的反射，于是

```
det_wrong = − det_correct
```

而剔除谓词 [`our_gl.cpp:32`](our_gl.cpp#L32) 仍按 y-up 校准（`det<1` 剔除），结果**正面三角形的 det 变成大负数，被整批剔除**；开发者看到的现象通常是"模型不见了 / 只剩背面 / 换绕序才显示"，继而可能再去翻转 OBJ 绕序或把谓词改成 `det>...`，把两个本应成套的约定搅在一起。

另一种等价错误是不动矩阵、但在构造 `ABC` 前把屏幕 Y 重映射为像素行 `sy' = H−1−sy`（或对每个点做 Y 翻转）；以及在输出端把 [`write_tga_file`](main.cpp#L77) 改成 `vflip=false`（descriptor `0x20` top-left）或追加 [`flip_vertically()`](tgaimage.cpp#L192-L197)——后者不改变剔除，但会让最终图像上下颠倒，且与"数据行序/原点声明"失配。

默认配置之所以没暴露这个问题，是因为 [`main.cpp:62`](main.cpp#L62) 使用居中的 `700×700` 对称视口、且整条链路由上游作者一次写对；**一旦视口参数非对称或尺寸改变、需要自定义映射，符号约定就必须显式核对**。

### 5.2 最小复现输入（可直接复核）

**复现 A——OBJ 绕序 A/B（零修改二进制，输入即文件）**

- 输入文件：[`diag/min_front.obj`](diag/min_front.obj) 与 [`diag/min_back.obj`](diag/min_back.obj)（内容见 §4.1，唯一差别是 `f` 行顶点顺序）。
- 命令：`./build/tinyrenderer diag/min_front.obj` 与 `./build/tinyrenderer diag/min_back.obj`。
- 预期（实测）：正面 281777 个非背景像素；反绕序 **0** 像素（`diag/out_min_front.tga` vs `diag/out_min_back.tga`）。

**复现 B——非对称视口 Y 符号翻转（harness D1/D2，调用真实 `rasterize`）**

固定同一个正面 clip（标准相机 `eye=(0,0,3)` 下的三角形 `A=(-1,-1,0),B=(1,-1,0),C=(-1,1,0)`，其 NDC 为 `(-1,-1),(1,-1),(-1,1)`），在 `800×800` 缓冲上使用非对称矩形 `(x,y,w,h)=(0,0,800,200)`（底部 1/4 高的条带）：

| 配置 | Viewport Y 行 | 三个 screen 点 | `det(ABC)` | 谓词 | `rasterize()` 实写像素 | 产物 |
|---|---|---|---|---|---|---|
| D1 仓库标准（`+h/2`，y-up） | `{0,+100,0,100}` | `(0,0),(800,0),(0,200)` | `+1.6000e+05` | KEPT | **80527** | [`diag/asym_std.tga`](diag/asym_std.tga)（分析器测得非背景 80527，行 `y∈[0,200]`） |
| D2 y-down 误配（`−h/2`） | `{0,-100,0,100}` | `(0,200),(800,200),(0,0)` | `−1.6000e+05` | CULLED | **0** | [`diag/asym_flipy.tga`](diag/asym_flipy.tga)（0 非背景像素） |

最小内核甚至不需要 3D：直接用仓库的 `mat<3,3>` 对两组屏幕点求行列式即可复核符号反转（即 harness C/D 节所用的同一构造）：

```cpp
#include "geometry.h"
// 非对称视口 (0,0,800,200) 下同一正面三角形的两种 Y 约定
mat<3,3> up   = {{{0,0,1},{800,0,1},{0,200,1}}};   // y-up 标准映射
mat<3,3> down = {{{0,200,1},{800,200,1},{0,0,1}}}; // Y 取反后的 y-down 映射
// up.det()   = +160000  -> our_gl.cpp:32 放行
// down.det() = -160000  -> our_gl.cpp:32 直接 return，正面被剔除
```

harness 还包含 D3：另一非对称矩形 `(100,50,600,400)` 配标准矩阵，屏幕点 `(100,50),(700,50),(100,450)`，`det=+2.4e5` 仍 KEPT——证明**偏移和非等比缩放本身无害，有害的只有 Y 反射符号**。

### 5.3 同区域内的另外两个边界陷阱

1. **`<1` 阈值是像素尺度相关的。** 谓词把"纯背面剔除"和"小于 1 px² 丢弃"耦合在一个与坐标单位绑定的常量上。在屏幕像素空间它正确（§3.2：`det=+0.5` 的正面细三角形被丢）；但若有人把同一测试搬到 NDC（典型 det 量级为 4，见 §4.2）或 `[0,1]` 归一化坐标（det 量级 `≤1`），`det<1` 会把几乎所有三角形误杀。非对称/极小视口（例如 `h=2` 的条带、低分辨率离屏缓冲）会让正常三角形的像素 det 量级变小，更容易落入阈值。建议把两件事分开：纯绕序剔除用 `if (ABC.det() <= 0) return;`，面积过滤改用与视口缩放挂钩的阈值。
2. **三角形跨过投影中心时 `w` 变号，符号链反转，而本渲染器没有裁剪。** harness E 节边界输入：相机 `eye=(0,0,3), f=3`，三角形 `P0=(-1,-1,0)、P1=(1,-1,0)、P2=(0,1,4)`（`P2` 在投影中心 `z=3` 之后）。实测：

   ```
   v0 clip.w=+1.000   v1 clip.w=+1.000   v2 clip.w=-0.333
   N = cross(P1-P0,P2-P0) = (0,-8,4)
   N·(C-P0) = +4.0000e+00        # 几何上仍是正面
   w0w1w2   = -3.3333e-01        # 透视除法反转投影绕序
   screen   = (50,50),(750,50),(400,-650)
   det(ABC) = -4.9000e+05        # -> 被 our_gl.cpp:32 误剔除
   ```

   若顶点恰好在 `w=0`（`z=f`），除法产生 Inf/NaN，`NaN<1` 为 false 还会放行并使后续 `double→int` 边界转换进入未定义行为。生产模型（`obj/floor.obj` 及头部模型）的顶点都在合理区域、`w>0`，所以默认渲染正常；但任何自定义场景/相机若不做近裁剪，这是与坐标符号同级的隐患。

---

## 6. 核对与修复建议（诊断结论，不改动仓库源码）

若要在本仓库基础上自定义非对称视口或切换到 y-down 像素约定，必须把以下三件事**作为一个符号整体**同时核对：

1. **Viewport Y 缩放符号**：沿用仓库约定则保持 [`our_gl.cpp:20`](our_gl.cpp#L20) 的 `+h/2`（`(x,y)` 为左下角）；若改用 y-down 映射（`−h/2`，`(x,y)` 为左上角），则送进 `ABC` 的坐标绕序符号整体反转。
2. **剔除谓词方向**：y-up 空间用现状 `det < 1`（正面 `det>0` 保留）；若坐标改成 y-down，正面变为 `det<0`，纯剔除应改为剔除 `det>0` 的面、亚像素阈值相应改为 `det > -1` 一类的镜像条件；或者在构造 `ABC` 前把 Y 映射回 y-up，使 [`our_gl.cpp:32`](our_gl.cpp#L32) 原样有效。
3. **TGA 原点声明与缓冲行序**：保持 `screen.y` 直接索引缓冲时，写出必须用默认 `vflip=true` → 描述符 `0x00`（bottom-left），与 y-up 闭合；若缓冲改为 y-down 行序（行 0=顶部），写出应传 `vflip=false` → 描述符 `0x20`（top-left）且不要再做行翻转。读纹理侧的 [`flip_vertically`](tgaimage.cpp#L48-L49) 与 [`model.cpp:28`](model.cpp#L28) 的 `1-uv.y` 是同一约定族的另一端，改动 Y 约定时需一并回归纹理方向。

推荐的最小验证流程就是本报告的 §4–§5：先用 [`diag/min_front.obj`](diag/min_front.obj)/[`diag/min_back.obj`](diag/min_back.obj) 做绕序 A/B（期望像素数 >0 vs 0），再用 [`diag/diag_report.cpp`](diag/diag_report.cpp) 的 D1/D2 在目标视口参数下打印 `det` 与 `rasterize()` 像素计数，最后用 [`diag/analyze_tga.py`](diag/analyze_tga.py) 检查输出 TGA 的描述符与查看器方向。

---

## 7. 复现实验清单

```sh
# 1) 构建未修改的仓库
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j

# 2) OBJ 绕序最小 A/B（§4.1）
./build/tinyrenderer diag/min_front.obj && cp framebuffer.tga diag/out_min_front.tga
./build/tinyrenderer diag/min_back.obj  && cp framebuffer.tga diag/out_min_back.tga
python3 -I diag/analyze_tga.py diag/out_min_front.tga --map
python3 -I diag/analyze_tga.py diag/out_min_back.tga

# 3) 符号链 + 非对称视口 harness（§4.2/§5.2）
g++ -std=c++20 -O2 -Wall -I. diag/diag_report.cpp \
    our_gl.cpp model.cpp tgaimage.cpp -o diag/diag_report
./diag/diag_report > diag/sign_chain_output.txt 2>diag/sign_chain_stderr.txt
cat diag/sign_chain_output.txt
python3 -I diag/analyze_tga.py diag/asym_std.tga --map
python3 -I diag/analyze_tga.py diag/asym_flipy.tga

# 4) 真实地板模型端到端方向（§4.3）
mkdir -p diag/run_floor && cp obj/floor.obj obj/floor_*.tga diag/run_floor/
(cd diag/run_floor && ../../build/tinyrenderer floor.obj)
python3 -I diag/analyze_tga.py diag/run_floor/framebuffer.tga --map
```

`diag/` 目录交付物：

| 文件 | 作用 |
|---|---|
| `diag/diag_report.cpp` | 符号链 harness 源码（A–E 五节），链接仓库真实源文件 |
| `diag/diag_report` | 已编译 harness 二进制 |
| `diag/sign_chain_output.txt` / `sign_chain_stderr.txt` | harness 完整 stdout / 模型加载日志 |
| `diag/EVIDENCE.txt` | 汇总 A/B 像素计数、地板分析与 harness 输出 |
| `diag/min_front.obj` / `min_back.obj` | 最小绕序 A/B 输入 |
| `diag/analyze_tga.py` | 无第三方依赖的 TGA(RLE) 分析器，输出包围盒与查看器方向 ASCII 图 |
| `diag/out_min_front.tga` / `out_min_back.tga` | 未修改二进制对两个最小 OBJ 的输出 |
| `diag/asym_std.tga` / `asym_flipy.tga` | 非对称视口标准/Y 翻转两种矩阵下 `rasterize()` 的真实输出 |
| `diag/run_floor/` | 真实 `obj/floor.obj` 的运行目录与 `framebuffer.tga` |

**验收要点对照**：背面剔除实现（[`our_gl.cpp:31-32`](our_gl.cpp#L31-L32)）、屏幕坐标变换（[`our_gl.cpp:19-29`](our_gl.cpp#L19-L29)、[`main.cpp:60-62`](main.cpp#L60-L62)）、Y 轴翻转约定（[`tgaimage.cpp:120`](tgaimage.cpp#L120)、[`tgaimage.cpp:48-49`](tgaimage.cpp#L48-L49)、[`model.cpp:28`](model.cpp#L28)）均已引用到文件与行号及函数；绕序/Y 翻转/面朝向的符号关系由 §2.6 恒等式与 §3 状态表完整给出；非对称视口的最易错误与最小复现输入见 §5（含 OBJ A/B 与可执行矩阵对照两组证据）。
