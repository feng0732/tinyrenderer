# 非均匀缩放下的法线方向技术报告

**报告文件**：`normal-transform-nonuniform-scale.md`
**分析对象**：`0326-tinyrenderer-7-cc4866e8`（ssloy/tinyrenderer，切线空间法线贴图版本，C++17/20，无第三方图形库）
**验收焦点**：法线变换与非均匀缩放（normal transform under non-uniform scale）
**日期**：2026-12-02
**证据方式**：所有数值均由本仓库自带的 `geometry.h` 矩阵/向量代码与 `our_gl.cpp` 的真实 `lookat / init_perspective / init_viewport` 计算，复核程序与完整输出保存在 `normal_report/verify_normal.cpp`、`normal_report/verify_output.txt`（编译运行命令见第 11 节）。

---

## 0. 结论速览（TL;DR）

| 问题 | 结论 | 源码依据 |
|---|---|---|
| 当前代码是否使用逆转置？ | **是。** 顶点着色器对 `ModelView` 调用 `invert_transpose()` 并左乘法线，这正是法线矩阵 `N=(M^{-1})^T` 的标准用法；该实现用余子式/行列式返回 `C/det(M)=(M^{-1})^T`，数学正确。 | `main.cpp:20`、`geometry.h:106-111`、`geometry.h:129-133` |
| 归一化在哪一步？ | OBJ 法线加载时归一化一次（`model.cpp:23`）；**顶点变换后不归一化**（`main.cpp:20`）；片元对插值结果做 4 分量 `normalized`（`main.cpp:32`）；法线贴图解码后归一化（`model.cpp:73`）；切线映射结果再归一化（`main.cpp:35`）；反射向量归一化（`main.cpp:36`）。 | 见第 3.3 节状态表 |
| 当前程序实际会遇到非均匀缩放吗？ | **现状不会。** 本仓库没有独立的 `Model` 矩阵变量；`main.cpp` 中唯一的变换矩阵 `ModelView` 只由 `lookat(eye{-1,0,2}, center{0,0,0}, up{0,1,0})` 构成，`center=0` 时平移块为单位阵，线性部分是正交旋转（实测 `det=1`）。非均匀缩放只有在“模型矩阵被改变”（新增 `Model` 或把缩放乘进 `ModelView`）后才进入路径。 | `main.cpp:4,56-62`、`our_gl.cpp:7-13`、`verify_output.txt` 第 2-13 行 |
| 非均匀正缩放时逆转置是否正确？ | **正确。** 两个独立算例中，代码路径输出与“缩放后三角形边叉积”的几何法线完全一致（夹角 0.000°）；朴素地用 `S·n` 变换法线分别偏差 **35.26°** 和 **46.59°**。 | 第 4 节，`verify_output.txt` 第 24-60 行 |
| 奇异矩阵（det=0）会怎样？ | `invert_transpose()` 的分母就是行列式，**除零无任何守卫**，返回矩阵混入 `NaN/±Inf`，法线变 `NaN`；若三角形仍通过屏幕面积剔除（如 `S=diag(2,1,0)` 实测 `ABC.det=156524` 放行），NaN 经反射项进入光照系数，最终 `std::min<int>(255, double)` 把 NaN 转成 `INT_MIN`（x86-64/g++13 实测 `-2147483648`），截断到 `uint8_t` 为 0 → **存活片元写成黑色**。 | `geometry.h:110`、`our_gl.cpp:32`、`main.cpp:39-42`；第 6 节 |
| 负缩放（det<0）会怎样？ | 逆转置本身仍给出正确的“ authored 法线协变变换”（如 `S=diag(-1,1,1)` 得 `(-1,-1,1)/√3`），但叉积恒等式带 `det(S)=-1` 符号，使“同绕序缩放边的叉积”与 `Nn` **反平行**（实测 dot=-1）；光栅化的硬编码绕序剔除 `ABC.det()<1` 把该三角形判定为背面（屏幕 det 从 `+76088` 翻成 `-342397`）→ **正反面集合整体反转、模型被剔除/内外翻转**；切线 Darboux 帧手性也翻为左手（实测 `dot(T1×B1,Ng1)=-1`）。 | `our_gl.cpp:31-32`、`main.cpp:27-33`；第 7 节 |
| 切线空间输入会怎样？ | 法线贴图 texel 是**原始 UV 切空间**向量，代码用“缩放后位置边重建的 T/B 行 + 逆转置几何法线行”组成混合帧 `D`，再做 `D^T·n_ts`。正非均匀缩放下宏观几何法线仍对，但贴图细节被重定向的混合帧映射：正交原帧 + `S=diag(2,1,1)` + texel `(1,0,1)/√2` 的复刻结果与“先重建原模型法线再走 `S^{-T}`”的一致结果相差 **18.43°**；斜 UV 帧下 `T·B=0.316`，`D` 非正交，`D^T` 不是逆矩阵，事后归一化无法纠正方向。负缩放还会使帧手性反转。 | `model.cpp:71-74`、`main.cpp:27-35`；第 8 节 |
| 最大的架构性风险？ | 光照方向 `l` 在构造函数里也用**同一个 `ModelView`** 变换（`main.cpp:15`）。一旦把含非均匀缩放的 Model 链折叠进 `ModelView`，光源方向会被缩放各向异性扭曲（归一化只能消长度、不能修方向）；同时 4×4 逆转置作用于 `w=0` 方向会在结果的 `w` 分量产生伪齐次项，而本仓库的 `normalized(vec4)` 对 **4 个分量（含 w）** 求模，平移+缩放时可把法线彻底拉偏（实测 `w=-8.66`，4 分量归一化后 `w=-0.995`）。 | `main.cpp:15`、`geometry.h:75-81`；第 3.4、5、9 节 |

**一句话结论**：本仓库“用逆转置变换法线”这一核心机制是**正确且符合教科书的**，在当前纯刚体相机矩阵下没有非均匀缩放问题；但代码把“模型→视空间”的所有职责（顶点位置、顶点法线、切线帧边、光照方向）都压在同一个 4×4 `ModelView` 上，且归一化作用在含 `w` 的 `vec4` 上、奇异/负行列式无守卫、剔除绕序硬编码、切线帧不做正交化与手性维护。**当模型矩阵加入非均匀缩放（尤其带平移、零轴或负轴）时，必须按第 10 节的边界修补，否则光照几何一致性会在法线、剔除、切线细节、光源四个环节同时被破坏。**

---

## 1. 代码事实：四条相关路径的源码地图

### 1.1 矩阵状态：只有 `ModelView`，没有独立的“模型矩阵”

`our_gl.cpp:4` 定义全局矩阵：

```cpp
mat<4,4> ModelView, Viewport, Perspective; // "OpenGL" state matrices
```

`main.cpp:4` 只声明使用其中两个：

```cpp
extern mat<4,4> ModelView, Perspective; // "OpenGL" state matrices and
extern std::vector<double> zbuffer;
```

`main()` 中矩阵的建立顺序（`main.cpp:53-62`）：

```cpp
constexpr vec3  light{ 1, 1, 1};
constexpr vec3    eye{-1, 0, 2};
constexpr vec3 center{ 0, 0, 0};
constexpr vec3     up{ 0, 1, 0};

lookat(eye, center, up);                                   // build the ModelView   matrix
init_perspective(norm(eye-center));                        // build the Perspective matrix
init_viewport(width/16, height/16, width*7/8, height*7/8); // build the Viewport    matrix
```

`lookat` 的实现（`our_gl.cpp:7-13`）：

```cpp
void lookat(const vec3 eye, const vec3 center, const vec3 up) {
    vec3 n = normalized(eye-center);
    vec3 l = normalized(cross(up,n));
    vec3 m = normalized(cross(n, l));
    ModelView = mat<4,4>{{{l.x,l.y,l.z,0}, {m.x,m.y,m.z,0}, {n.x,n.y,n.z,0}, {0,0,0,1}}} *
                mat<4,4>{{{1,0,0,-center.x}, {0,1,0,-center.y}, {0,0,1,-center.z}, {0,0,0,1}}};
}
```

即 `ModelView = R · T(-center)`，其中 `R` 的三行是相机基向量 `(l,m,n)`（正交归一），`T(-center)` 是平移。**当前 `center=(0,0,0)`，所以 `T=I`，`ModelView=R` 是纯刚体旋转**。复核程序用真实 `lookat` 打印出的矩阵（`verify_output.txt:2-6`）：

```
0.894427  0.000000  0.447214  0.000000
0.000000  1.000000  0.000000  0.000000
-0.447214 0.000000  0.894427  0.000000
0.000000  0.000000  0.000000  1.000000
```

> 术语澄清：仓库里的 `Model` 类（`model.h` / `model.cpp`）是**网格数据**（顶点/法线/UV/贴图），不是变换矩阵。本程序中“把模型放进场景”的变换矩阵只有 `ModelView` 一个。因此题目所说“模型矩阵改变”在本代码库中的落点只有两种：① 新增 `mat<4,4> Model` 并把顶点/法线链路改为 `ModelView * Model`（或令 `ModelView = lookat(...) * Model`）；② 直接修改 `lookat` 产出的 `ModelView`（例如注入缩放）。本报告对两种接入方式分别给出结论。

### 1.2 顶点与法线的变换调用点（`main.cpp` 的 `PhongShader`）

```cpp
14    PhongShader(const vec3 light, const Model &m) : model(m) {
15        l = normalized((ModelView*vec4{light.x, light.y, light.z, 0.})); // 光方向 -> 视坐标
16    }
18    virtual vec4 vertex(const int face, const int vert) {
19        varying_uv[vert]  = model.uv(face, vert);
20        varying_nrm[vert] = ModelView.invert_transpose() * model.normal(face, vert);  // ← 法线逆转置
21        vec4 gl_Position = ModelView * model.vert(face, vert);                         // ← 位置直接乘
22        tri[vert] = gl_Position;
23        return Perspective * gl_Position;                         // in clip coordinates
24    }
```

注意两个输入的齐次分量约定不同：

- 位置：`Model::vert()` 返回 `vec4{v[0],v[1],v[2],1}`（`model.cpp:16-18`，`vec4` 的 `w` 默认初始化为 1），即 `w=1` 的**点**，平移必须生效。
- 法线：`Model::normal(face,vert)` 返回 `norms[...]`，而 `norms` 由 `vec4 n; for i in 0..2 iss>>n[i]; norms.push_back(normalized(n));` 填入（`model.cpp:20-23`），`w` 保持默认 `0`，即 `w=0` 的**方向**，平移不应影响它。
- 光源：构造时显式 `vec4{..., 0.}`（`main.cpp:15`），同样是方向约定。

### 1.3 矩阵求逆转置的实现语义（`geometry.h`）

```cpp
95    double det() const { return dt<ncols>::det(*this); }
99    double cofactor(const int row, const int col) const {
100       mat<nrows-1,ncols-1> submatrix;
101       for (int i=nrows-1; i--; )
102           for (int j=ncols-1;j--; submatrix[i][j]=rows[i+int(i>=row)][j+int(j>=col)]);
103       return submatrix.det() * ((row+col)%2 ? -1 : 1);
104   }
106   mat<nrows,ncols> invert_transpose() const {
107       mat<nrows,ncols> adjugate_transpose; // transpose to ease determinant computation, check the last line
108       for (int i=nrows; i--; )
109           for (int j=ncols; j--; adjugate_transpose[i][j]=cofactor(i,j));
110       return adjugate_transpose/(adjugate_transpose[0]*rows[0]);
111   }
113   mat<nrows,ncols> invert() const { return invert_transpose().transpose(); }
117   mat<ncols,nrows> transpose() const { ... }
```

设 `C` 为余子式矩阵（`C[i][j]=cofactor(i,j)`），则伴随矩阵 `adj(M)=C^T`，且

```
M^{-1} = adj(M)/det(M) = C^T / det(M)
```

第 110 行的分母 `adjugate_transpose[0]*rows[0]` 是 `C` 的第 0 行与原矩阵 `M` 第 0 行的点积：

```
C[0]·M[0] = Σ_j M[0][j]·C[0][j] = det(M)     // 沿第 0 行余子式展开，见 geometry.h:174-180
```

所以函数返回的是

```
C / det(M) = (M^{-1})^T
```

**尽管内部变量名 `adjugate_transpose` 有误导性，`invert_transpose()` 的数学返回值确实是“逆的转置”，即法线矩阵 `N`。** 调用处 `N * n` 走的是 `geometry.h:129-133` 的 `mat*vec`（`ret[i]=lhs[i]*rhs`，即第 i 行点积向量），得到 `n' = N·n = (M^{-1})^T n`，方向正确。复核程序对 `S=diag(2,1,1)` 打印的 `invert_transpose()` 正是 `diag(0.5,1,1)`（`verify_output.txt:28-32`），与解析解一致；对当前旋转 `ModelView`，返回值等于 `ModelView` 本身（旋转满足 `R^{-T}=R`，`verify_output.txt:7-11`）。

> 同一方法在 `our_gl.cpp:39` 还被用于 3×3 屏幕 barycentric 求解（`ABC.invert_transpose() * vec3{...}`），那是光栅化坐标反解，与法线无关，不要混淆。

### 1.4 片元着色器：切线帧与最终法线、光照（`main.cpp:26-44`）

```cpp
26  virtual std::pair<bool,TGAColor> fragment(const vec3 bar) const {
27      mat<2,4> E = { tri[1]-tri[0], tri[2]-tri[0] };
28      mat<2,2> U = { varying_uv[1]-varying_uv[0], varying_uv[2]-varying_uv[0] };
29      mat<2,4> T = U.invert() * E;
30      mat<4,4> D = {normalized(T[0]),                          // 切线 T（视空间）
31                    normalized(T[1]),                          // 副切线 B（视空间）
32                    normalized(varying_nrm[0]*bar[0] + varying_nrm[1]*bar[1] + varying_nrm[2]*bar[2]), // 插值几何法线
33                    {0,0,0,1}}; // Darboux frame
34      vec2 uv = varying_uv[0] * bar[0] + ...;
35      vec4 n = normalized(D.transpose() * model.normal(uv));   // 切线空间法线 -> 视空间
36      vec4 r = normalized(n * (n * l)*2 - l);                  // 反射方向
37      double ambient  = .4;
38      double diffuse  = 1.*std::max(0., n * l);
39      double specular = (.5+2.*sample2D(model.specular(), uv)[0]/255.) * std::pow(std::max(r.z, 0.), 35);
40      TGAColor gl_FragColor = sample2D(model.diffuse(), uv);
41      for (int channel : {0,1,2})
42          gl_FragColor[channel] = std::min<int>(255, gl_FragColor[channel]*(ambient + diffuse + specular));
43      return {false, gl_FragColor};
44  }
```

法线贴图解码在 `model.cpp:71-74`：

```cpp
71  vec4 Model::normal(const vec2 &uv) const {
72      TGAColor c = normalmap.get(uv[0]*normalmap.width(), uv[1]*normalmap.height());
73      return normalized(vec4{(double)c[2],(double)c[1],(double)c[0],0}*2./255. - vec4{1,1,1,0});
74  }
```

`TGAColor` 的内存序是 **BGRA**（`tgaimage.h:23-27`，`std::uint8_t bgra[4]`；README 第 53 行也注明 “attention, BGRA order”）。因此 `c[2]=R、c[1]=G、c[0]=B`，第 73 行把 `(R,G,B)` 解码为切线空间 `(nx,ny,nz) ∈ [-1,1]` 并归一化——这是标准的 `_nm_tangent.tga` 约定（贴图加载后缀见 `model.cpp:52`：`load_texture("_nm_tangent.tga", normalmap)`；仓库内 `obj/floor/floor_nm_tangent.tga`、`obj/african_head/african_head_nm_tangent.tga`、`obj/diablo3_pose/diablo3_pose_nm_tangent.tga`、`obj/boggie/*_nm_tangent.tga` 均存在）。

光栅化剔除在 `our_gl.cpp:27-32`：

```cpp
28  vec4 ndc[3] = { clip[0]/clip[0].w, clip[1]/clip[1].w, clip[2]/clip[2].w };
29  vec2 screen[3] = { (Viewport*ndc[0]).xy(), ... };
31  mat<3,3> ABC = {{ {screen[0].x, screen[0].y, 1.}, {screen[1].x, screen[1].y, 1.}, {screen[2].x, screen[2].y, 1.} }};
32  if (ABC.det()<1) return; // backface culling + discarding triangles that cover less than a pixel
```

`ABC.det()` 的符号就是屏幕空间三角形绕序的有向面积符号；阈值 `<1` 同时承担背面剔除与亚像素三角形丢弃。**该绕序约定是硬编码的，不感知模型矩阵行列式符号。**

---

## 2. 数学推导：为什么位置和法线必须用不同变换

### 2.1 位置是点，法线是余向量（covector）

设模型→视空间的仿射矩阵（4×4）线性部分为 `M`（3×3，含缩放/旋转；平移只作用于 `w=1` 的点）。

- 位置（点）：`p' = M p + t`，齐次写法 `[p';1] = [[M,t],[0,1]] [p;1]`。平移、缩放、旋转全部直接作用。
- 切向量（沿表面的方向，如边 `e=p1-p0`）：`e' = M e`（`w=0`，平移消失）。
- 法线是“与切平面正交”的方向。要求变换后仍与变换后的切向量正交：

```
n' · (M e) = 0  对所有切向 e
⇔  (M^T n') · e = 0
⇔  M^T n' ∝ n
⇔  n' ∝ (M^{-1})^T n
```

即**法线矩阵 `N = (M^{-1})^T`**（逆转置），变换后通常再归一化。这就是 `main.cpp:20` 的做法。

若错误地用位置矩阵直接变换法线 `n' = M n`（“顺手把法线当位置变”），只有在 `M` 为**均匀缩放 + 正交旋转**（即 `M = kR`，`k>0`）时方向才恰好正确；非均匀缩放时必然偏。

### 2.2 边叉积恒等式（几何地面真值）

对任意可逆 3×3 矩阵 `M` 与向量 `a,b`：

```
(M a) × (M b) = det(M) · (M^{-1})^T · (a × b)
```

因此，对一个绕序为 `(p0,p1,p2)`、原几何法线 `n0 ∝ e1×e2`（`e1=p1-p0, e2=p2-p0`）的三角形：

```
g' = (M e1) × (M e2) = det(M) · |e1×e2| · N n0
```

- `det(M)>0`（正常缩放/旋转）：缩放后同绕序边叉积方向 = `normalize(N n0)`，逆转置法线与几何一致。
- `det(M)<0`（负缩放/镜像）：多一个负号，`g'` 与 `N n0` **反平行**。这不是逆转置算错，而是“顶点绕序的朝向”被反向变换了——它直接驱动第 7 节的剔除与手性问题。
- `det(M)=0`（奇异）：`M^{-1}` 不存在，恒等式仍形式成立但 `N` 无定义，数值上表现为除零/NaN（第 6 节）。

### 2.3 本仓库的状态转移链（含归一化点）

```
OBJ "vn x y z" (model.cpp:19-23)
   └─ normalized()  ← 归一化点①（加载期，vec4 w=0）
        n_m (unit, w=0)
          │  main.cpp:20  N = ModelView.invert_transpose() = (MV^{-1})^T
          │  n_v_raw = N · n_m          ← 顶点变换后【不归一化】
          ▼
        varying_nrm[3] (vec4)
          │  rasterize 用透视校正 barycentric bc_clip (our_gl.cpp:40-41)
          │  main.cpp:32  Σ bar_i varying_nrm[i] → normalized()  ← 归一化点②（4 分量！）
          ▼
        D 的第 3 行 N_geo（视空间几何法线）

OBJ 顶点/UV/位置
   p(w=1) ──main.cpp:21 MV·p──▶ tri[] (视空间) ──main.cpp:23 Perspective──▶ clip
        └─ rasterize:28 /w → ndc ─:29 Viewport → screen ─:31-32 ABC.det 绕序剔除
   tri 边 ──main.cpp:27 E；UV 差 ─:28 U；T=U⁻¹E ─:29
        └─ normalized(T[0]), normalized(T[1])  ← 归一化点③（T/B 行）

_nm_tangent.tga 像素 (BGRA)
   └─ model.cpp:72-73 (c2,c1,c0)*2/255−1 → normalized()  ← 归一化点④（切线空间 n_ts）
          │  main.cpp:35  D^T · n_ts → normalized()       ← 归一化点⑤（最终视空间 n）
          ▼
        n_eye ──main.cpp:36 反射 r=normalized(2(n·l)n−l)  ← 归一化点⑥
光源 light=(1,1,1)，w=0
   └─ main.cpp:15 ModelView·L → normalized()               ← 归一化点ⓛ（注意复用 MV）
          ▼
        l_eye ──main.cpp:38 diffuse=max(0,n·l)；:39 spec=pow(max(r.z,0),35)
                 └─ :41-42 乘贴图并 min<int>(255, …) 写 framebuffer
```

`geometry.h:79-81` 的归一化是模板化的，对 `vec4` 会把 **`w` 一并计入模长**：

```cpp
template<int n> vec<n> normalized(const vec<n>& v) { return v / norm(v); } // norm = sqrt(v*v)，n=4 时含 w
```

这一点在第 3.4 节被证明是真实的隐患。

---

## 3. 对“当前实现”的明确判定

### 3.1 是否使用逆转置？——是，且实现正确

- 调用点唯一（法线语义）：`main.cpp:20`。
- 实现：`geometry.h:106-111` 的余子式/行列式法，返回 `(M^{-1})^T`（第 1.3 节证明）。
- 乘法方向：`N * n`（`geometry.h:129`），与公式 `n'=(M^{-1})^T n` 一致。
- 复核程序用本仓库代码对对角缩放矩阵验证：`S=diag(2,1,1)` 时 `invert_transpose()` 输出 `diag(0.5,1,1)`，`N·n0` 归一化后与缩放三角形叉积完全相同（夹角 0.000°）。

**所以报告的第一个核心问题的答案是肯定的：当前代码已经使用逆转置，而不是直接用 `ModelView` 乘法线。** 这比许多手写渲染器（直接 `ModelView * normal`）正确。

### 3.2 现状下逆转置退化为“旋转法线”

当前 `ModelView=R`（正交旋转，`center=0`），故 `N=R^{-T}=R`。对样例法线 `n0=(1,-1,1)/√3` 与真实相机旋转，程序输出（`verify_output.txt:12-13`）：

```
N * n = (0.774597, -0.577350, 0.258199, w=0.000000)
normalized(N*n) = (0.774597, -0.577350, 0.258199, w=0.000000)   # 长度保持为 1
```

即现状渲染中法线只经历相机旋转，长度不变，`main.cpp:20` 省略顶点级归一化没有可观测误差（仅有 ~1e-16 级浮点误差）。我们也实际构建并运行了工程：`cmake -S . -B build && cmake --build build` 成功，`./build/tinyrenderer obj/floor.obj` 正常加载 `floor_nm_tangent.tga (512x512/24)` 并写出 `framebuffer.tga`，基线可用。

### 3.3 归一化步骤清单（回答“在哪一步归一化”）

| # | 位置 | 作用对象 | 分量维度 | 非均匀缩放后的充分性 |
|---|---|---|---|---|
| ① | `model.cpp:23` | OBJ `vn` | vec4（w=0，模只含 xyz） | 保证输入单位；缩放后 `Nn` 长度会随方向改变，需后续归一化 |
| ⓛ | `main.cpp:15` | 光方向 `ModelView·L` | **vec4（含 w）** | 当前 MV 末行 `[0,0,0,1]`、输入 w=0，输出 w=0，无害；但若复用含 Model 链且……（见第 9 节，缩放作用于 xyz 方向失真） |
| ② | `main.cpp:32` | 三顶点 `varying_nrm` 的重心插值 | **vec4（含 w）** | 对同一常矩阵且 w 链路干净时等价于 `normalize(N·Σbar n)`；一旦 4×4 逆转置产生伪 w（3.4），4 分量模被污染 |
| ③ | `main.cpp:30-31` | Darboux 的 T/B 行（缩放后边的 UV 梯度） | vec4（边 w=0） | 消去缩放对 T/B 长度的影响，但**保留方向重定向**，且不做 T⊥B 正交化 |
| ④ | `model.cpp:73` | 法线贴图 texel 解码 | vec4（w=0） | 在原始切空间内归一化，与模型缩放无关 |
| ⑤ | `main.cpp:35` | `D^T·n_ts` 的最终视空间法线 | **vec4（含 w）** | 只做单位化，不能纠正基选择错误（第 8 节） |
| ⑥ | `main.cpp:36` | 反射向量 `2(n·l)n−l` | vec4 | 完全依赖 ⑤ 的 `n` 正确 |

关键事实：**顶点变换后（`main.cpp:20`）没有归一化**；归一化被推迟到片元的插值之后（`main.cpp:32` 用于建帧、`main.cpp:35` 用于最终法线）。对“一个三角形内矩阵恒定”的情形，`Σ bar_i (N n_i) = N (Σ bar_i n_i)`（`N` 是线性的），所以“变换未归一化 → 插值 → 归一化”与“变换后逐顶点归一化 → 插值 → 再归一化”是两种略有差异的平滑法线近似，但前者在数学上恰好对应“先插值原始法线再走法线矩阵”，对平面/共享法线场景是自洽的。真正的问题出在 4 分量归一化与混合切线帧（下文）。

### 3.4 隐蔽陷阱：4×4 逆转置会给 `w=0` 方向制造非零 `w`，而 `normalized(vec4)` 含 `w`

设仿射矩阵 `M=[[A,t],[0,1]]`（`A` 为 3×3 线性部分，`t` 为平移列），则

```
M^{-T} = (M^{-1})^T = [[A^{-T}, 0],[-t^T A^{-T}, 1]]
```

把它作用于方向 `n̂=(n,0)`（OBJ 法线/光方向都是 w=0）：

```
M^{-T}·(n,0) = (A^{-T} n,  −t^T A^{-T} n)
```

**结果的第 4 分量一般非零**——平移信息通过逆转置的底行“漏”进了方向向量的 `w`。而本仓库的 `normalized(vec4)` 把这个伪 `w` 计入模长。

**边界输入 A（仅改相机目标点，不涉及缩放）**：`lookat(eye=(-1,0,2), center=(1,0,0), up=(0,1,0))`（复核程序 0b 段，`verify_output.txt:15-18`），样例法线 `n=(1,-1,1)/√3`：

```
N_off·n = (0.816497, -0.577350, 0.000000, w=0.577350)
normalized(vec4)  = (0.707107, -0.500000, 0.000000, w=0.500000)   # ← 当前代码的归一化方式
仅归一化 xyz       = (0.816497, -0.577350, 0.000000)               # ← 方向应有的结果
```

也就是说，**只要 `lookat` 的 `center` 不是原点（或矩阵链里出现带平移的 Model），当前代码的法线归一化就已经被伪 w 污染**。在随仓库 `main.cpp` 的常量（`center={0,0,0}`）下 `t=0`，伪 w 恰为 0，问题休眠。

**边界输入 B（平移 + 非均匀缩放）**：`M = T(10,20,30)·S_A`，`S_A=diag(2,1,1)`（复核程序第 8 段，`verify_output.txt:120-129`）：

```
M = [[2,0,0,10],[0,1,0,20],[0,0,1,30],[0,0,0,1]]
M^{-T}·n0 = (0.288675, -0.577350, 0.577350, w=-8.660254)
normalized(vec4)        = (0.033168, -0.066336, 0.066336, w=-0.995037)   # 法线几乎被 w 轴接管
只归一化 xyz（正确边界）= (0.333333, -0.666667, 0.666667)                 # 与算例 A 的几何法线一致
```

污染会沿 `main.cpp:32 → D 第 3 行 → main.cpp:35` 继续传播（`D` 的 `gn.w=-0.995` 还会让 `D^T·n_ts` 的 w 非零，再被第 35 行的 4 分量归一化二次计入）。这是“模型矩阵改变”后最容易被忽略、但对光照破坏最直接的缺陷之一。

---

## 4. 两个非均匀缩放算例（源码函数实算 + 解析推导）

**公共三角形**（复核程序 `verify_normal.cpp` 的共享数据段）：

```
p0=(0,0,0), p1=(1,1,0), p2=(0,1,1)
e1 = p1-p0 = (1,1,0)
e2 = p2-p0 = (0,1,1)
n0 = normalize(e1×e2) = normalize(1,-1,1) = (1,-1,1)/√3 ≈ (0.57735,-0.57735,0.57735)
```

复核程序链接的是项目真实的 `geometry.h`（`mat`/`vec`/`normalized`/`invert_transpose`）与 `our_gl.cpp` 的真实相机/投影/视口代码；下列“程序实测”列摘自 `normal_report/verify_output.txt`。

### 4.1 算例 A：`S_A = diag(2,1,1)`（x 方向拉伸 2 倍）

**解析推导**：

```
N_A = (S_A^{-1})^T = diag(1/2, 1, 1)
N_A·n0 = (1/(2√3), -1/√3, 1/√3) ∝ (1, -2, 2)
|(1,-2,2)| = 3  ⇒  n_A^correct = (1,-2,2)/3 = (0.333333, -0.666667, 0.666667)
```

缩放后的边与几何地面真值：

```
e1' = S_A e1 = (2,1,0)
e2' = S_A e2 = (0,1,1)
e1'×e2' = (1·1−0·1, 0·0−2·1, 2·1−1·0) = (1,-2,2)   ✓ 与 N_A n0 同向
```

叉积恒等式校验：`det(S_A)·N_A(e1×e2) = 2·N_A(1,-1,1) = 2·(0.5,-1,1) = (1,-2,2)` ✓。

**程序实测**（`verify_output.txt:24-41`）：

| 量 | 数值 |
|---|---|
| `S_A.det()` | `2.000000` |
| 代码路径 `N_A·n0` 原始值（`main.cpp:20` 等价） | `(0.288675, -0.577350, 0.577350, w=0)` |
| 代码路径归一化结果（`main.cpp:32/35` 等价） | `(0.333333, -0.666667, 0.666667)` |
| 与缩放边叉积归一化的夹角 | **`0.000000°`，dot=1.000000** |
| 朴素错误变换 `normalize(S_A·n0)` | `(0.816497, -0.408248, 0.408248)` |
| 朴素结果与正确法线夹角 | **`35.264390°`**（cos=2/√6） |

**光照后果**（取 `L=(1,1,1)/√3`，与 `main.cpp:55` 的 `light{1,1,1}` 同向；此处用单位光便于复核）：

```
正确逆转置：diffuse = max(0, n_A·L) = (1−2+2)/(3√3) = 1/(3√3) = 0.192450
朴素 S·n：  diffuse = (2−1+1)/(√6·√3) = 2/√18       = 0.471405
```

同一面片在错误变换下漫反射强度被放大到约 2.45 倍——这就是“法线方向不保持光照几何一致性”的可观测色差。

### 4.2 算例 B：`S_B = diag(2,3,1)`（x、y 分别缩放 2、3）

**解析推导**：

```
N_B = diag(1/2, 1/3, 1)
N_B·n0 = (1/(2√3), −1/(3√3), 1/√3) ∝ (3, −2, 6)
|(3,−2,6)| = √49 = 7  ⇒  n_B^correct = (3,−2,6)/7 = (0.428571, −0.285714, 0.857143)

e1' = (2,3,0), e2' = (0,3,1)
e1'×e2' = (3·1−0·3, 0·0−2·1, 2·3−3·0) = (3,−2,6)   ✓
```

**程序实测**（`verify_output.txt:43-60`）：

| 量 | 数值 |
|---|---|
| `S_B.det()` | `6.000000` |
| 代码路径归一化结果 | `(0.428571, -0.285714, 0.857143)` |
| 与缩放边叉积夹角 | **`0.000000°`** |
| 朴素 `normalize(S_B·n0)` | `(0.534522, -0.801784, 0.267261)` |
| 朴素结果与正确法线夹角 | **`46.587722°`** |
| 正确法线的 diffuse（`L=(1,1,1)/√3`） | `(3−2+6)/(7√3) = 1/√3 = 0.577350` |
| 朴素变换的 diffuse | `(2−3+1)/(√14·√3) = 0` → **该面片在该光源下直接变黑**（程序打印 `0.000000`） |

算例 B 说明：非均匀比例越悬殊、法线与缩放轴越不对齐，朴素位置式变换的误差越大，甚至把本来迎光的面算成背光。

### 4.3 对照：均匀缩放 `S=2I` 为什么无害

程序第 3 段（`verify_output.txt:62-79`）：`N=0.5I`，`N·n0=n0/2`，归一化后仍是 `n0=(0.577,-0.577,0.577)`；朴素 `S·n` 归一化也得到同一向量；连“光被 S 变换”都因各向同性而方向不变（`(2,2,2)` 归一化仍是 `(1,1,1)/√3`）。**结论：缩放误差只来自“非均匀”（各轴比例不同）；均匀缩放 + 刚体旋转的组合下，本仓库现有归一化链路完全正确。**

### 4.4 两个算例在真实相机/剔除链中的屏幕行列式

复核程序用真实 `lookat/init_perspective/init_viewport`（800×800，viewport `(50,50,700,700)`）复刻 `our_gl.cpp:28-32` 的屏幕 `ABC.det()`（`verify_output.txt:41,60`）：

| 矩阵链 | 屏幕 `ABC.det()` | `our_gl.cpp:32` 判定 |
|---|---|---|
| 恒等 Model（仅视图） | `76088.424234` | 通过 |
| `View·S_A` | `195655.948031` | 通过（正缩放不改绕序符号） |
| `View·S_B` | `586967.844094` | 通过 |

正行列式缩放只改变屏幕面积（det 数值增大），不翻转绕序，剔除不受影响。

---

## 5. 奇异矩阵（`det(M)=0`）的表现

### 5.1 除零点就在 `invert_transpose()` 的分母

`geometry.h:110`：

```cpp
return adjugate_transpose/(adjugate_transpose[0]*rows[0]);   // 分母 == det(M)，无 |det| 检查、无回退
```

当模型矩阵含零缩放轴（或退化变换）时 `det=0`，这里执行矩阵标量除法 `C/0.0`。IEEE-754 下：余子式为 0 的项得到 `0/0=NaN`，非零余子式得到 `±Inf`；代码没有任何守卫，也没有断言。

**边界输入 `S_sing = diag(2,0,1,1)`**（y 轴缩放为 0；`verify_output.txt:81-91`），程序实测 `S_sing.invert_transpose()` 返回：

```
-nan -nan -nan -nan
-nan  inf -nan -nan
-nan -nan -nan -nan
-nan -nan -nan -nan
```

（对角矩阵的余子式矩阵本应为 `diag(0,2,0,0)`；除以 `det=0` 后，`C11=2/0=+Inf`，所有 `0/0` 项为 NaN。）随后 `N·n0` 与 `normalized` 全部为 NaN：

```
N*n0 = (-nan, -nan, -nan, w=-nan)
normalized(N*n0) = (-nan, -nan, -nan, w=-nan)
normalized(vec4{0,0,0,0}) = (-nan,-nan,-nan,w=-nan)   # norm()=0 时 normalized 同样除零
```

### 5.2 NaN 能否到达帧缓冲？取决于三角形是否先被剔除

`rasterize` 的剔除只看屏幕面积绕序（`our_gl.cpp:32`），不看法线。复核程序把两种零轴输入接入真实相机链（`verify_output.txt:93-95`）：

| 奇异输入 | 屏幕 `ABC.det()` | 结果 |
|---|---|---|
| `diag(2,0,1)`（塌缩模型 y；本相机 `lookat` 的 `m=(0,1,0)`，模型 y 正好映射到视 y） | `0.000000` | 屏幕三角形共线 → `det<1` 被剔除，**到不了片元着色器** |
| `diag(2,1,0)`（塌缩模型 z，相对相机倾斜） | `156524.758425` | **通过剔除，NaN 法线进入光照** |

这说明“奇异缩放 = 必然崩溃/花屏”并不准确：**若退化轴在当前视角下投影成零面积，三角形会被绕序/面积剔除顺手挡住；但只要塌缩平面相对相机有倾斜投影，退化三角形仍会被光栅化，NaN 沿着色链路传播。**

### 5.3 NaN 在本着色器算术里的具体结局（可复核）

复核程序第 9 段原样复刻 `main.cpp:36-42` 的运算顺序（`verify_output.txt` 第 9 段）：

```
n.l = -nan ; r.z = -nan
diffuse = max(0., n.l) = 0.000000      // main.cpp:38：NaN 在第二参数，0.0 < NaN 为 false，std::max 三元式取第一参数 0
specular = nan                          // main.cpp:39：std::max(r.z, 0.) 的 NaN 在【第一】参数 → 返回 NaN；pow(NaN,35)=NaN
total light factor = nan
std::min<int>(255, 200*factor) = -2147483648
```

两个容易误判的细节：

1. 漫反射行写的是 `std::max(0., n * l)`（`main.cpp:38`），NaN 位于第二参数，在 libstdc++ 的三元实现下被“吞掉”为 0；
2. 高光行写的是 `std::max(r.z, 0.)`（`main.cpp:39`），NaN 位于第一参数，`std::max(NaN,0.)` 返回 NaN，于是 `specular` 与总光照系数变 NaN。

最后 `main.cpp:41-42` 的 `std::min<int>(255, gl_FragColor[channel]*(ambient+diffuse+specular))` 要求把 `double NaN` 转成 `int`（模板显式指定 `int`）。浮点→整数转换遇到 NaN 是**未定义行为**；在实测工具链（g++ 13.3、x86-64）上 `cvttsd2si` 产生 `INT_MIN=-2147483648`，`std::min(255, INT_MIN)=INT_MIN`，赋给 `TGAColor::bgra[channel]`（`uint8_t`）时按模 256 截断，低 8 位为 `0x00` → **该通道写成 0，即存活的退化三角形片元呈黑色**（其他平台/优化级别下可能是任意值）。注意深度测试在片元着色之前（`our_gl.cpp:44`），而深度写入在着色之后（`our_gl.cpp:47`）；这些 NaN 片元 `discard=false`，仍会把深度写进 z-buffer 并在 `framebuffer.set`（`our_gl.cpp:48`）落黑，从而遮挡后续正常片元。

### 5.4 奇异情形的修复边界（详见第 10 节）

- 在调用 `invert_transpose()` 前计算线性部分行列式（或 3×3 奇异值）；`|det| < ε` 时不要做除法，改用安全回退：跳过该对象/三角形、或用变换后三角形边的叉积作为几何法线、或对缩放轴加最小钳制（`scale = max(abs(s), ε)·sign(s)`）并在报告/日志中告警。
- 给 `normalized()` 加零向量守卫（模长 `< ε` 返回约定法线或 `(0,0,1)`），避免 `0/0`。
- 颜色写入前对光照因子做 `std::isfinite` 检查。

---

## 6. 负缩放（`det(M)<0`）的表现

### 6.1 逆转置对负缩放仍然“方向正确”，但绕序符号翻转

**边界输入 `S_neg = diag(-1,1,1)`**（关于 yz 平面镜像，`verify_output.txt:97-103`）：

```
det(S_neg) = -1
N_neg = S_neg^{-T} = diag(-1,1,1)
N_neg·n0 归一化 = (-0.577350, -0.577350, 0.577350) = (-1,-1,1)/√3
```

而缩放后**同绕序**边的叉积：

```
e1' = (-1,1,0), e2' = (0,1,1)
e1'×e2' = (1·1−0·1, 0·0−(−1)·1, (−1)·1−1·0) = (1,1,-1)
归一化 = (0.577350, 0.577350, -0.577350)
```

两者点积 `dot(Nn, 叉积) = -1.000000`，**严格反平行**。这正是第 2.2 节恒等式中 `det(M)=-1` 的符号因子：

```
(M e1)×(M e2) = det(M)·N·(e1×e2) = -1 · N·(1,-1,1) 方向
```

含义需要分清（报告在此给出明确立场）：

- 对 **OBJ  authored 法线字段 `vn`**（作为模型空间的法向方向），`N=(M^{-1})^T` 是正确的协变变换，**不应再乘 `sign(det)`**。镜像一个带平滑法线的闭合模型时，镜像后外表面的真实外法线就是 `N n`（对正交镜像 `N=S`，恰好把法线的 x 分量取反，与“镜像后的实体外法线”一致）。
- 但三角形**顶点索引绕序**被方向反转矩阵翻转了朝向：变换后同绕序边叉积携带 `-det` 因子，与 `Nn` 反向。光栅化的正面判定、由边重建的切线帧手性都建立在“绕序朝向 = 法线朝向”的假设上，于是负缩放会同时打断剔除与切线帧（见 6.2、6.3、第 8 节）。

### 6.2 硬编码绕序剔除导致正反面集合反转（实测）

同一三角形接入真实相机链（`verify_output.txt:103`）：

```
屏幕 ABC.det：恒等模型        =  76088.424234  → 通过（pass）
              View·S_neg      = -342397.909055  → CULLED（our_gl.cpp:32 的 det<1）
```

单个三角形在负缩放下直接被剔除。对**闭合网格**，每个三角形的屏幕绕序符号都翻转，因此通过 `ABC.det()<1` 的集合整体换成原来的“背面”集合：原本朝向相机的正面被丢弃，远侧/内侧三角形取而代之；由于正面不再写 z-buffer，远侧片元会通过深度测试并被着色——视觉上表现为模型消失、内外翻转、轮廓与遮挡关系错误。本渲染器没有双面光照（`main.cpp` 中没有 `gl_FrontFace` 等价物，片元直接用插值法线做 `max(0,n·l)`），所以即使背面集合渲染出来，光照符号也与预期相反。

**修复边界**：为每个对象记录 `facing_flip = (ModelMatrix.det() < 0)`，把 `rasterize` 的剔除条件参数化（例如 `if ((flip ? ABC.det()> -1 ... ) ...)`，更清晰的做法是在组装三角形时按 `det` 符号交换后两个顶点索引，或给 `rasterize` 传 `bool cull_front`/绕序方向）；注意阈值 `<1` 还兼作亚像素剔除，改写时应保留面积下限语义（如 `std::abs(ABC.det()) < 1` 的退化判定 + 带符号的朝向判定分离）。

### 6.3 负缩放使切线 Darboux 帧变为左手系（实测）

第 8 节的正交帧算例在 `S_neg` 下（`verify_output.txt:116-118`）：

```
T1n = normalize(S_neg·T0) = (-0.707107, 0.707107, 0)
Ng1n = normalize(N_neg·N0) = (-0.707107, -0.707107, 0)
B1n = (0,0,1)
dot(T1n × B1n, Ng1n) = -1.000000   # 正缩放时该值为 +1
```

即 `T×B` 与帧第三行几何法线反向，`D` 从右手正交帧变成左手帧；法线贴图 `n_ts` 的 z（高度）分量映射方向随之翻转，凹凸细节变成“反凹凸”。这与 6.2 是同一根源（行列式符号）在切线空间的表现。

---

## 7. 光照输入路径与模型矩阵的耦合

`main.cpp:55` 的光源是世界/场景空间常量 `light{1,1,1}`，在 shader 构造时**只用一次**矩阵变换（`main.cpp:14-16`）：

```cpp
PhongShader(const vec3 light, const Model &m) : model(m) {
    l = normalized((ModelView*vec4{light.x, light.y, light.z, 0.}));
}
```

在当前代码里 `ModelView` 是纯视图矩阵，所以光被正确地旋转到视空间（方向 w=0 的约定正确）。但这行代码与 `main.cpp:20-21` **共享同一个全局 `ModelView`**。一旦按“模型矩阵改变”的常见接法把含非均匀缩放的 `Model` 折叠进 `ModelView`（`ModelView = lookat(...) * Model`），光源向量也会被模型缩放变换——而光源是场景中的方向，**只应经过视图（相机）变换，不应经过模型缩放**。

算例 A/B 的实测（`verify_output.txt:39,58`）：

| 输入光 `L=(1,1,1)` | 经 `S_A` 后 `l_bad` | 经 `S_B` 后 `l_bad` | 正确（仅视图=单位时） |
|---|---|---|---|
| 变换结果归一化 | `(0.816497,0.408248,0.408248)` | `(0.534522,0.801784,0.267261)` | `(0.577350,0.577350,0.577350)` |

注意 `main.cpp:15` 外层的 `normalized` 会把长度重新拉成 1，**掩盖“被缩放”的长度迹象，但方向错误被保留**。用算例 A 的正确法线 `n_A=(1,-2,2)/3` 与被错误缩放的光计算，diffuse 从正确的 `0.192450` 变成 `0.272166`（程序第 40 行）；算例 B 下为 `0.229081`（第 59 行）。若同时法线也误用 `S·n`，算例 A 会得到 `n_naive·l_bad = 4/6 = 0.6667` 的严重过亮。

**修复边界**：保持 `View`（`lookat` 产物）与 `Model` 两个矩阵分离；光源在构造 shader 时只用 `View` 变换（或在 CPU 侧把世界光转到视空间后传入），顶点/法线链路才使用 `View·Model`（或分别 `Model` 法线矩阵 + `View` 旋转）。

---

## 8. 切线空间输入在非均匀缩放下的表现

这是本渲染器实际点亮每个像素的路径（所有随仓库模型都带 `_nm_tangent.tga`，基线运行已确认 floor 法线贴图加载成功），因此必须单独分析。

### 8.1 代码的帧构造本质

`main.cpp:27-29` 中 `E` 的两行是**视空间位置边**（`tri[]` 来自 `ModelView*vert`，`main.cpp:21-22`），`U` 是 UV 差矩阵；由 `E = U·[T;B]` 解出 `T=U^{-1}E`，其两行就是 UV 参数化的切向量/副切向量（位置导数方向）。随后：

- `D` 的第 0、1 行 = `normalize(M_chain·e` 类的**位置式线性像**再归一化）；
- `D` 的第 2 行 = `normalize((M_chain^{-1})^T·n_v)`（**法线式变换**的 OBJ 顶点法线）；
- `main.cpp:35` 用 `D^T·n_ts = nx·T + ny·B + nz·N_geo` 把贴图 texel（原始切空间坐标）组合成视空间法线。

在纯刚体 `ModelView=R` 下，三条轴都被同一正交旋转作用，帧保持正交归一与手性，`D` 就是旋转后的原始 TBN，结果正确。**引入非均匀缩放后，这个帧是“位置式切轴 + 法线式几何轴”的混合体，且代码不做 Gram-Schmidt 正交化、不检查手性。**

### 8.2 可计算例子：正交原帧被非均匀缩放重定向（偏差 18.43°）

复核程序第 7 段用与 `main.cpp:27-35` 完全相同的 `mat<2,4> E / mat<2,2> U / D` 构造复刻（`verify_normal.cpp` 的 `shader_style_tangent_map`）。取一个**原始 TBN 严格正交归一、且轴方向与缩放轴斜交**的三角形：

```
T0 = (1,1,0)/√2 ≈ (0.707107, 0.707107, 0)   # UV u 方向（切线）
B0 = (0,0,1)                                 # UV v 方向（副切线）
N0 = T0×B0 = (1,-1,0)/√2 ≈ (0.707107,-0.707107,0)
三角形 p0=0, p1=T0, p2=B0；uv0=(0,0), uv1=(1,0), uv2=(0,1) ⇒ U=I
缩放 S7 = diag(2,1,1)；法线贴图 texel n_ts = (1,0,1)/√2（x 切线分量与 z 几何分量各半）
```

代码在缩放下实际构造的帧（程序实测，`verify_output.txt:111-113`）：

```
T1   = normalize(S7·T0)      = (2,1,0)/√5  = (0.894427, 0.447214, 0)
B1   = normalize(S7·B0)      = (0,0,1)      = (0,0,1)
Ng1  = normalize(S7^{-T}·N0)= (1,-2,0)/√5 = (0.447214,-0.894427,0)
```

按 `main.cpp:35` 的公式（`n_ts=(nx,ny,nz)` 的三个系数分别乘 `D` 的第 0/1/2 行）：

```
n_code = normalize( nx·T1 + ny·B1 + nz·Ng1 )，nx=nz=1/√2, ny=0
       = normalize( (1/√2)(T1+Ng1) )
       = (3,-1,0)/√10 = (0.948683, -0.316228, 0)     # 程序实测，夹角对照见下
```

一致的正确处理应当是：texel 坐标是在**原始正交切空间**里定义的，先重建缩放前的模型空间扰动法线，再对整个方向应用法线矩阵：

```
n_model = nx·T0 + ny·B0 + nz·N0
        = (1/√2)·(1,1,0)/√2 + (1/√2)·(1,-1,0)/√2
        = (1, 0, 0)
n_ref   = normalize(S7^{-T}·n_model) = normalize(diag(1/2,1,1)·(1,0,0)) = (1,0,0)
```

程序实测两者夹角（`verify_output.txt:107-110`）：

```
code result = (0.948683, -0.316228, 0.000000)
correct     = (1.000000,  0.000000, 0.000000)
angle       = 18.434949°，dot = 0.948683
```

即同一个法线贴图凸起细节，在非均匀缩放后被当前混合帧映射到偏离一致变换 **18.43°** 的方向；片元末尾的 `normalized`（`main.cpp:35`）只把向量单位化，无法纠正这种基解释错误。

### 8.3 帧非正交的证据（斜 UV/边配置）

第 4 节公共三角形（`e1=(1,1,0), e2=(0,1,1)`，`U=I`）在 `S_A` 下，代码帧的 T/B 行为（`verify_output.txt` 第 26、30 行与第 7 段同类计算）：

```
T = normalize(2,1,0) = (2,1,0)/√5
B = normalize(0,1,1) = (0,1,1)/√2
T·B = 1/√10 ≈ 0.316228   （未缩放时 T0·B0 = e1·e2/(|e1||e2|) = 1/(√2·√2)=0.5，本身已斜；
                           非均匀缩放把它进一步改变）
```

当 `D` 的行不再两两正交时，`D^T` 在代数上**不是**基变换逆矩阵（正交帧下才有 `D^{-1}=D^T`）；代码用 `D^T·n_ts` 做的是“以 `D` 的行为基向量的线性组合”，公式本身对任意基都能算出一个向量，但 texel 分量 `(nx,ny,nz)` 是按**原正交切空间**编码的，复用在被缩放扭曲的基上就会产生第 8.2 节的方向偏差。标准做法是对 T/B/N 做 Gram-Schmidt 正交化并保持与几何法线一致，或直接在模型空间解码后整体走法线矩阵（第 10 节修复边界）。

### 8.4 负缩放下切线帧手性反转

见 6.3 与 `verify_output.txt:116-118`：`det(M)<0` 时 `dot(T1×B1,Ng1)=-1`，D 成左手系，法线贴图 z 分量的凹凸朝向反转。这与剔除翻转必须一起处理。

### 8.5 缺少法线贴图时的静默回退

若某模型没有 `_nm_tangent.tga`（或加载失败），`normalmap` 是默认构造的 `TGAImage`（`w=h=0, data` 为空）。`TGAImage::get` 在 `!data.size()` 时返回 `TGAColor{}`（全 0，`tgaimage.cpp:172-173`），于是 `Model::normal(uv)`（`model.cpp:73`）得到：

```
(c[2],c[1],c[0]) = (0,0,0)  ⇒  (0,0,0)*2/255 − (1,1,1) = (-1,-1,-1)
normalized ⇒ (-1,-1,-1)/√3 ≈ (-0.577,-0.577,-0.577, w=0)
```

即**着色器没有“无法线贴图就退回 `varying_nrm`”的分支**——`main.cpp:35` 恒走贴图路径，缺图时所有片元使用一个固定的异常切线法线（有限但错误）。仓库随附的 7 个 OBJ（floor、african_head 及其眼睛、diablo3_pose、boggie 的 head/body/eyes）都有对应 `_nm_tangent.tga`，基线运行也确认加载成功，所以现网资产不触发；但引入新模型/缩放实验时这是一个需要知道的边界。

---

## 9. 风险清单（按触发条件与后果排序）

| ID | 风险 | 源码位置 | 触发边界 | 可观测后果 | 严重度 |
|---|---|---|---|---|---|
| R1 | **新增 Model 矩阵但法线行仍只取 `ModelView.invert_transpose()`** | `main.cpp:20` vs `:21` | 加入独立 `Model` 缩放，顶点用 `MV*Model*v`，法线不改 | 位置被非均匀缩放、法线完全不响应缩放（停留在视图旋转），光照几何彻底不一致 | 高（最常见接入错误） |
| R2 | 4×4 逆转置作用于 `w=0` 方向产生伪 w，`normalized(vec4)` 计入 w | `geometry.h:106-111,79-81`；`main.cpp:20,32,35` | 矩阵链含平移（非原点 `center` 或带平移的 Model）+ 任意缩放 | 法线被伪 w 拉偏；实测平移+`diag(2,1,1)` 时归一化法线 w=-0.995、xyz 几乎归零 | 高 |
| R3 | 非均匀缩放本身：若改用 `M·n`（位置式）或切线帧混合处理不当 | `main.cpp:20,35` | `M` 含非均匀对角/剪切缩放 | 几何法线偏差可达 35°/47°（算例 A/B）；切线细节偏差 18.4°（§8.2） | 高 |
| R4 | 奇异矩阵无守卫，`invert_transpose()` 除零 | `geometry.h:110` | 某缩放轴为 0 / 矩阵秩亏 | 法线 NaN/Inf；放行的三角形经高光项传播 NaN，颜色转换 UB，实测片元写黑并污染 z-buffer | 高（边界输入下必现） |
| R5 | 负行列式导致绕序符号翻转，剔除硬编码 | `our_gl.cpp:32` | `Model.det()<0`（负缩放/镜像） | 正面集合被剔除、背面集合渲染，模型内外翻转；实测屏幕 det `+76088→-342397` | 高 |
| R6 | 负缩放下 TBN 手性反转 + 不正交化 | `main.cpp:29-35` | `det(M)<0` 且使用切线法线贴图 | 凹凸反向、T/B 斜交（`T·B=0.316` 量级），贴图法线方向错误 | 中高 |
| R7 | 光源复用含 Model 的 `ModelView` | `main.cpp:15` | 把 `View*Model` 赋给全局 `ModelView` 且光在构造时变换 | 光方向被非均匀缩放扭曲（归一化掩盖长度），diffuse/specular 整体错误 | 中高 |
| R8 | 顶点变换后不归一化 + 片元 4 分量归一化 | `main.cpp:20,32` | 配合 R2 或极端缩放（`Nn` 长度悬殊） | 插值权重被未归一化长度间接影响；伪 w 下归一化方向错误 | 中 |
| R9 | 缺少 `_nm_tangent.tga` 时静默使用 `(-1,-1,-1)/√3` | `model.cpp:71-74`、`tgaimage.cpp:172-173` | 新模型无切线贴图/路径后缀不匹配 | 全模型固定异常法线，无任何回退告警之外的渲染保护（加载失败仅 stderr） | 中 |
| R10 | `std::min<int>(255, double)` 对 NaN 的浮点→整数转换 | `main.cpp:41-42` | R4 发生且 NaN 到达颜色项 | C++ 未定义行为；实测 g++/x86-64 落为 INT_MIN→uint8 0（黑片元），其他实现可能花屏 | 中（与 R4 叠加） |

**现状（不修改矩阵）下 R1-R8 均不触发**：随仓库 `main.cpp` 的 `ModelView` 是 `center=0` 的纯旋转，代码路径已被基线构建与 floor 渲染验证。风险全部集中在“模型矩阵改变为含缩放/平移/负轴/零轴”之后。

---

## 10. 可行修复边界（建议，不改变无缩放时的既有输出）

以下修复按“最小边界”到“完整边界”排列，均可在不引入第三方库、保持 `geometry.h` 风格的前提下落地；每条都给出**触发条件与回退边界**，保证 `M` 为正刚体/均匀缩放时数值退化为当前行为。

### 10.1 修复 A（核心，必做）：分离 View 与 Model，法线矩阵取完整链的逆转置、且只在 3 分量方向上归一化

建议在 `main.cpp` 增加 `mat<4,4> Model;`（默认单位阵；实验时可设 `Model = scale(...)`），每帧/每对象计算：

```cpp
mat<4,4> View = ModelView;                 // lookat() 的产物，保持不变
mat<4,4> MV   = View * Model;              // 模型 -> 视空间
```

顶点着色器内：

```cpp
// 位置：点，w=1，直接用完整 4x4
vec4 gl_Position = MV * model.vert(face, vert);

// 法线：方向。推荐用 3x3 线性块的逆转置，彻底避开 4x4 平移底行的伪 w：
mat<3,3> M3 = {{ {MV[0][0],MV[0][1],MV[0][2]},
                 {MV[1][0],MV[1][1],MV[1][2]},
                 {MV[2][0],MV[2][1],MV[2][2]} }};
mat<3,3> N3 = M3.invert_transpose();       // geometry.h 的 mat<3,3> 同样可用
vec3 n_world_or_eye = N3 * model.normal(face,vert).xyz();
varying_nrm[vert] = vec4{ normalized(n_world_or_eye).x,
                          normalized(n_world_or_eye).y,
                          normalized(n_world_or_eye).z, 0.0 };  // 顶点级归一化，w 恒 0
```

> 若希望保留“片元插值后归一化”的现有平滑近似，可不在 VS 归一化，但必须让 `varying_nrm` 的 `w` 恒为 0（用 3×3 法线矩阵），并把 `main.cpp:32/35` 的 `normalized` 换成对 `vec3`（`.xyz()`）归一化。**关键边界是：方向向量永远不要带着有意义的 w 进入 `normalized(vec4)`。**

光源改回只用视图矩阵（修复 R7）：

```cpp
l = normalized((View * vec4{light.x, light.y, light.z, 0.}).xyz()); // 或直接 normalized(light) 后随 View 旋转
```

这样算例 A/B 的法线结果与本报告第 4 节完全一致（夹角 0°），且第 3.4 节的伪 w 污染消失。

### 10.2 修复 B（奇异守卫，R4/R10）

在构造法线矩阵前检查行列式：

```cpp
double det3 = M3.det();
if (!std::isfinite(det3) || std::abs(det3) < 1e-12) {
    // 边界回退：该对象/三角形跳过光照法线变换，或用变换后几何边叉积：
    //   vec3 geo_n = normalized(cross((MV*p1).xyz()-(MV*p0).xyz(),
    //                                (MV*p2).xyz()-(MV*p0).xyz()));
    // 或对缩放参数做 eps 钳制后再求逆；至少把该片元按无法线/告警处理。
}
```

并给 `normalized` 增加零向量保护（`geometry.h:79`）：

```cpp
template<int n> vec<n> normalized(const vec<n>& v) {
    double l = norm(v);
    return l > 1e-30 ? v / l : vec<n>{};   // 零/NaN 边界返回零向量，由调用方回退
}
```

颜色写入前加 `if (std::isfinite(factor)) ...`，避免 NaN→int 的 UB。

### 10.3 修复 C（负缩放剔除与绕序，R5）

- 在对象级计算 `bool negative = Model.det() < 0;`（3×3 线性块行列式；`geometry.h` 已有 `det()`）。
- 把 `rasterize()` 的剔除改为“朝向判定与面积判定分离”：先用 `std::abs(ABC.det()) < 1` 丢亚像素/退化三角形，再按 `negative` 选择保留哪一符号的绕序；或在提交三角形前对 `negative` 对象交换 `clip[1]` 与 `clip[2]`（等价翻转索引绕序）。
- 法线仍按修复 A 的 `N3` 变换，**不要**对法线乘 `sign(det)`（第 6.1 节论证）；需要的是翻转剔除侧与切线帧手性。

### 10.4 修复 D（切线空间一致化，R3/R6，二选一）

**方案 D1（改动小、与现有结构兼容）**：保留 `main.cpp:27-33` 的帧，但对 `D` 的三行做正交化并强制手性一致：

```cpp
vec3 T = normalized(T[0].xyz());
vec3 N = normalized(interp_n.xyz());
T = normalized(T - N * (T*N));          // Gram-Schmidt：T 正交于 N
vec3 B = cross(N, T);                   // 用 N×T 重建副切线，保证 (T,B,N) 右手正交；
                                         // 负缩放对象（修复 C 的 negative 标志）可令 B = -cross(N,T)
vec4 n = normalized(vec4{T.x*n_ts.x + B.x*n_ts.y + N.x*n_ts.z,
                         T.y*n_ts.x + B.y*n_ts.y + N.y*n_ts.z,
                         T.z*n_ts.x + B.z*n_ts.y + N.z*n_ts.z, 0.});
```

**方案 D2（数学最干净，推荐用于长期维护）**：在模型空间用**原始** UV 导数构建一次 TBN（或直接使用 OBJ/切线属性），片元中先解码出模型空间扰动法线 `n_model`，再用修复 A 的同一法线矩阵 `N3` 变换到视空间：

```cpp
vec3 n_model = T_model*n_ts.x + B_model*n_ts.y + N_model*n_ts.z; // 原始正交切空间
vec3 n_eye   = normalized(N3 * n_model);                           // 与几何法线同一套法线矩阵
```

这保证几何法线与贴图细节走完全相同的协变变换，第 8.2 节的 18.43° 偏差归零；负缩放时 `N3` 自带正确符号，配合修复 C 的剔除翻转即可。

### 10.5 修复边界与兼容性

- 所有修复在 `Model=I`（或 `Model=kI`、正刚体）时：`N3` 退化为视图旋转/等比缩放倒数，归一化后与现状逐分量一致（本报告第 3.2、4.3 节已用实测确认），因此不会改变随仓库模型的基线渲染。
- 最小可接受补丁集 = **A（3×3 逆转置 + xyz 归一化 + 光只用 View）+ B（det/零向量守卫）+ C（负行列式翻转剔除）**；D 用于解决切线贴图在非均匀缩放下的细节偏差。
- 不建议的“修复”：直接对所有法线乘 `sign(det)`、或把 `normalized` 改成只除 xyz 却继续传含伪 w 的 4×4 结果、或在负缩放时简单关闭背面剔除（会引入过度绘制与内部面光照错误）。

---

## 11. 可复核边界输入与复现方法

### 11.1 一键复现本报告全部数值

```sh
cd /srv/fb2/feng0732/0326-tinyrenderer-7-cc4866e8
g++ -std=c++17 -O2 -Wall -I. \
    normal_report/verify_normal.cpp our_gl.cpp tgaimage.cpp \
    -o normal_report/verify_normal
./normal_report/verify_normal | tee normal_report/verify_output.txt
```

该程序直接 `#include "../our_gl.h"` 并链接项目的 `our_gl.cpp`、`tgaimage.cpp`，因此矩阵运算、`normalized`、`invert_transpose`、真实 `lookat/init_perspective/init_viewport` 与 `ABC.det()` 屏幕链全部来自本仓库源码，而非外部数值库。程序段落与本报告章节对应：

| 程序段 | 输出文件行 | 支撑的结论 |
|---|---|---|
| §0 当前相机矩阵与法线变换 | `verify_output.txt:1-13` | 现状只用刚体 ModelView；逆转置退化为旋转；长度保持 |
| §0b `center=(1,0,0)` | `:15-18` | 平移进入 4×4 逆转置 → 伪 w 污染 4 分量归一化 |
| 共享三角形 | `:20-22` | 两个算例的公共输入 |
| 例 A `diag(2,1,1)` | `:24-41` | 逆转置 0° 一致；朴素变换偏 35.26°；光照数值；剔除通过 |
| 例 B `diag(2,3,1)` | `:43-60` | 0° 一致；朴素偏 46.59°；朴素 diffuse=0；光被缩放 |
| 均匀 `2I` 对照 | `:62-79` | 均匀缩放无害 |
| 奇异 `diag(2,0,1)` | `:81-95` | 除零产生 NaN/Inf；`diag(2,0,1)` 被剔除、`diag(2,1,0)` 放行 |
| §9 NaN 光照仿真 | `verify_output.txt` 末尾 | NaN 经 specular 传播；`NaN→int` 实测 `INT_MIN` |
| 负缩放 `diag(-1,1,1)` | `:97-103` | `Nn` 与绕序叉积反平行 dot=-1；屏幕 det 翻号被剔除 |
| 切线算例 | `:105-118` | 代码帧结果 vs 一致变换差 18.43°；负缩放帧手性 dot=-1 |
| 平移+缩放 4×4 | `:120-129` | 伪 w=-8.66；4 分量归一化 `w=-0.995`；xyz 边界正确 |

工程本体也已构建通过：

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
./build/tinyrenderer obj/floor.obj     # 写出 framebuffer.tga，加载 floor_nm_tangent.tga 成功
```

### 11.2 可独立手算复核的边界输入表

| 边界输入 | 期望状态转移 | 复核值 |
|---|---|---|
| `n0=(1,-1,1)/√3`，`M=diag(2,1,1)` | `N=M^{-T}=diag(.5,1,1)` → 归一化 | `(1,-2,2)/3 = (0.3333,-0.6667,0.6667)` |
| 同上，`M=diag(2,3,1)` | `N=diag(.5,1/3,1)` → 归一化 | `(3,-2,6)/7 = (0.4286,-0.2857,0.8571)` |
| 同上，`M=2I` | `N=.5I` → 归一化 | `n0=(0.5774,-0.5774,0.5774)` |
| `M=diag(2,0,1)` | `det=0`，`C=diag(0,2,0,0)`，`C/det` | 含 `Inf` 与 `NaN`；`Nn0` 全 NaN |
| `M=diag(2,1,0)` + 真实相机 | 屏幕 `ABC.det()` | `156524.76 > 1` 放行 → NaN 到片元 |
| `M=diag(-1,1,1)` | `det=-1`；`Nn0` vs `(Me1)×(Me2)` | `(-1,-1,1)/√3` vs `(1,1,-1)/√3`，dot=-1；屏幕 det `-342397.91 < 1` 剔除 |
| `T(10,20,30)·diag(2,1,1)`，`n=n0,w=0` | `M^{-T}n` 的 w 分量 | `-t^T A^{-T}n = -15/√3 = -8.660254` |
| 切线帧 `T0=(1,1,0)/√2,B0=(0,0,1),N0=(1,-1,0)/√2`，`S=diag(2,1,1)`，`n_ts=(1,0,1)/√2` | 代码 `D^T n_ts` 归一化 | `(3,-1,0)/√10 = (0.948683,-0.316228,0)` |
| 同上，一致法线矩阵参考 | `normalize(S^{-T}(nxT0+nzN0))` | `(1,0,0)`；夹角 `18.4349°` |
| 法线贴图缺失 | `get()` 返回零色 → 解码 | `normalized(-1,-1,-1,0) = (-0.5774,-0.5774,-0.5774)` |

---

## 12. 最终判定

1. **当前代码使用逆转置**：`main.cpp:20` 的 `ModelView.invert_transpose()` 经 `geometry.h:106-111` 的余子式/行列式实现返回 `(ModelView^{-1})^T`，是法线变换的正确矩阵；归一化分布在加载（`model.cpp:23`）、片元插值后（`main.cpp:32`）、切线映射后（`main.cpp:35`）等处，顶点变换后刻意不归一化。
2. **在随仓库的默认参数下没有非均匀缩放**：`ModelView` 是 `center=0` 的纯刚体 `lookat`，逆转置退化为正交旋转，法线长度与光照几何一致，工程构建与 floor 渲染基线通过。
3. **一旦模型矩阵加入非均匀缩放**：逆转置核心本身能给出正确的几何法线（两个算例与边叉积 0° 一致，而朴素 `M·n` 偏差 35.26°/46.59°）；但接入方式必须避免 R1（缩放不进法线矩阵）、R2（4×4 伪 w + 4 分量归一化）、R7（光被模型缩放）。
4. **奇异矩阵**无守卫、除零产生 NaN/Inf，能否出黑片元取决于屏幕剔除；实测 `diag(2,1,0)` 放行后 NaN 经高光项进入颜色转换并在工具链上落为黑色。
5. **负缩放**下逆转置法线仍正确表达 authored 法向，但 `det<0` 的叉积符号会翻转绕序、触发硬编码背面剔除（实测三角形被 cull、闭合网格正反面集合反转）并使切线帧左手化。
6. **切线空间输入**在非均匀缩放下由“缩放边帧 + 逆转置法线帧”混合映射，正交算例中与一致变换偏差 18.43°，斜帧下 D 非正交；需要正交化/手性维护或“模型空间解码后统一走法线矩阵”的修复。
7. 可行修复边界清晰且对默认渲染零回归：**3×3 逆转置 + xyz 方向归一化 + 光源只走 View + det/零向量守卫 + 负行列式翻转剔除 + 切线帧一致化**（第 10 节 A-D）。

> 附：本报告的全部数值均可通过第 11.1 节的命令由仓库源码重新计算；复核程序与原始输出位于 `normal_report/verify_normal.cpp` 与 `normal_report/verify_output.txt`。
