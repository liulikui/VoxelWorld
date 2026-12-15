# Cook–Torrance / GGX PBR 参考资料

配套讲解页（三页一套，互相有链接）：
- `docs/pbr-from-zero.html` — 入门篇（零基础，从"光打到表面会发生什么"讲到 GGX，13 个交互动图，不需要任何图形学前置）
- `docs/pbr-cook-torrance-ggx.html` — 原理篇（PBR / GGX / Cook–Torrance 三个术语，10 个动图）
- `docs/pbr-pipeline-implementation.html` — 实现篇（pbrDirect / skyIrradiance / modelStudioPS 三条链路逐行拆解 + 与当前仓库代码的差异核对）

本文件是资料清单 + 公式速查，供核对与深挖用。链接在 2026-12-15 检查可访问（标注 ✓ 的做过 HTTP 200 校验）。

---

## 一、原始文献（读公式必看）

| # | 文献 | 为什么值得读 | 链接 |
|---|---|---|---|
| 1 | Cook, Torrance, *A Reflectance Model for Computer Graphics*, ACM TOG 1(1), 1982 | 微表面 BRDF 的原始分式：D·G·F / (4·NoL·NoV) 与那个 4 的来历 | doi:10.1145/357290.357293 |
| 2 | Trowbridge, Reitz, *Average Irregularity Representation of a Rough Surface for Ray Reflection*, JOSA 65(5), 1975 | GGX 的 NDF 形状其实出自这里，"GGX" 是后来的命名 | doi:10.1364/JOSA.65.000531 |
| 3 | Walter, Marschner, Li, Torrance, *Microfacet Models for Refraction through Rough Surfaces*, EGSR 2007 | GGX 的规范定义、Smith G₁ 的解析式、重要性采样；命名也来自本文 | [cornell.edu PDF](https://www.cs.cornell.edu/~srm/publications/EGSR07-btdf.pdf) ✓ |
| 4 | Heitz, *Understanding the Masking-Shadowing Function in Microfacet-Based BRDFs*, JCGT 3(2), 2014 | 为什么高度相关 Smith 是对的、V-cavity 模型在掠射为什么出错 | [inria PDF](https://hal.inria.fr/hal-01024289/file/Heitz2014Microfacet.pdf) |
| 5 | Heitz, *Sampling the GGX Distribution of Visible Normals*, JCGT 7(4), 2018 | 重要性采样用 VNDF 而不是 NDF，收敛快很多 | [jcgt PDF](https://jcgt.org/published/0007/04/01/paper.pdf) ✓ |
| 6 | Schlick, *An Inexpensive BRDF Model for Physically-based Rendering*, CGF 13(3), 1994 | F = f0 + (1−f0)(1−V·H)⁵ 的出处 | doi:10.1111/1467-8659.1330233 |

## 二、工程实践（可直接对照代码）

| # | 文献 | 与本项目的关系 | 链接 |
|---|---|---|---|
| 7 | Karis, *Real Shading in Unreal Engine 4*, SIGGRAPH 2013 | α = rough²、相关式 Vis 的工程写法、split-sum 近似、环境 BRDF 的解析拟合 | [selfshadow PDF](https://blog.selfshadow.com/publications/s2013-shading-course/karis/s2013_pbs_epic_notes_v2.pdf) ✓ |
| 8 | Burley, *Physically-Based Shading at Disney*, SIGGRAPH 2012 | 感知粗糙度与 α 的映射、principled BRDF 的参数语义 | [disneyanimation PDF](https://media.disneyanimation.com/uploads/production/publication_asset/48/asset/s2012_pbs_disney_brdf_notes_v3.pdf) ✓ |
| 9 | Lagarde, de Rousiers, *Moving Frostbite to PBR*, SIGGRAPH 2014 | 漫反射的能量重归一化、环境光的验证方法、白炉测试思路 | [EA PDF](https://media.contentapi.ea.com/content/dam/eacom/frostbite/files/course-notes-moving-frostbite-to-pbr-v2.pdf) |
| 10 | Fdez-Agüera, *A Multiple-Scattering Microfacet Model for Real-Time Image-Based Lighting*, JCGT 8(1), 2019 | 单散射丢能的量化与补偿（E_ms = 1 − E_ss） | [jcgt PDF](https://www.jcgt.org/published/0008/01/03/paper.pdf) |
| 11 | Turquin, *Practical multiple scattering compensation for microfacet models*, 2019 | 另一种多散射补偿思路，可与第 10 篇对比 | 技术报告（École des Ponts） |
| 12 | Google Filament 渲染文档 | 直接可抄的 GLSL：`D_GGX` / `V_SmithGGXCorrelated` / `F_Schlick`，与项目的 Vis 写法同源 | [filament.html](https://google.github.io/filament/main/filament.html) ✓ |
| 13 | Neubelt, Pettineo, *Crafting a Next-Gen Material Pipeline for The Order: 1886*, 2013 | 电影级 PBR 管线的参数分层（f0、粗糙度、镜面反射率） | SIGGRAPH 2013 course notes |
| 14 | LearnOpenGL 中文版 · PBR 理论 | 入门最顺的一条路径：从渲染方程到 Cook–Torrance 的推导 | [learnopengl-cn](https://learnopengl-cn.github.io/07%20PBR/01%20Theory/) ✓ |
| 15 | Narkowicz, *ACES Filmic Tone Mapping Curve*, 2015 | 项目里 `ACESFilm()` 的拟合式出处（k=2.51/0.03/2.43/0.59/0.14） | 博客（knarkowicz.wordpress.com） |

## 三、公式速查（与项目实现对齐）

**D — Trowbridge–Reitz / GGX**

\[
D = \frac{\alpha^2}{\pi\big((N\cdot H)^2(\alpha^2-1)+1\big)^2},\qquad \alpha = r^2,\ r=\mathrm{clamp}(\text{roughness},0.045,1)
\]

**Vis — 高度相关 Smith（已除 4·NoL·NoV）**

\[
Vis = \frac{0.5}{(N\cdot L)\sqrt{(N\cdot V)^2(1-\alpha^2)+\alpha^2}+(N\cdot V)\sqrt{(N\cdot L)^2(1-\alpha^2)+\alpha^2}}
\]

即 \(Vis = G/(4(N\cdot L)(N\cdot V))\)，不要再额外乘 1/(4·NoL·NoV)。

**F — Schlick**

\[
F = f_0 + (1-f_0)(1-V\cdot H)^5
\]

**直接光合成（pbrDirect）**

\[
L = \frac{1-F}{\pi}\,albedo\,(N\cdot L)\,E_{sun} + D\,Vis\,F\,(N\cdot L)\,E_{sun} + L_{sss}
\]

**植被背光透射（SSS）**

\[
L_{sss} = albedo\cdot sss\cdot \mathrm{sat}(-N\cdot L)\cdot\big[0.55\,(V\cdot(-L))^3+0.45\big]\cdot\frac{E_{sun}}{\pi}
\]

**天空环境（skyIrradiance）**

\[
F_{ibl} = f_0+\big(\max(1-r,f_0)-f_0\big)(1-N\cdot V)^5
\]
\[
\text{skyMask} = \mathrm{smoothstep}(-0.15-0.4r,\ 0.34,\ up\cdot R)
\]
\[
L_{sky} = (1-F_{ibl})\,albedo\,E_{sky}(n) + \text{skyMask}\cdot F_{ibl}\cdot(\text{horizon}+0.64\,\text{zenith})(1-0.55r)
\]
\[
E_{sky}(n) = (0.25h+0.75h^2)\,\text{zenith} + \text{horizon}\,(0.43+0.37h),\quad h = 0.5+0.5\,(up\cdot n)
\]

**材质预览（modelStudioPS）**

\[
C_{studio} = albedo\cdot 0.34 + pbrDirect(\ldots)\cdot 0.72
\]

## 四、建议阅读顺序

1. **完全零基础**：先看 `pbr-from-zero.html`（本仓库，约 40 分钟），它把 ①光与表面的四种结局 → ②颜色是乘法 → ③N·L → ④微表面 → ⑤半程向量 H → ⑥D/G/F 三部门 → ⑦GGX vs Beckmann → ⑧Smith 遮挡 → ⑨菲涅尔 → ⑩材质球 → ⑪白炉 → ⑫色调映射 → ⑬一像素账单 串成一条线，再回来看 14、1、3。
2. **想弄懂术语**：14 → 1 → 3（先建立渲染方程与微表面的直觉，再看原始分式）。
3. **想改代码**：12 对照当前实现 → 7（Vis 与环境 BRDF）→ 10/11（多散射补偿）→ 本仓库实现篇第 10 节（当前代码核对）。
4. **想抓 bug**：4（遮蔽项的正确性）→ 10（能量损失的判据）→ 9（白炉与验证方法）。
5. **想采样/烘焙**：5（VNDF）→ 7（split-sum）。

## 五、术语对照

| 中文 | 英文 | 一句话 |
|---|---|---|
| 法线分布函数 | NDF / D | 给定方向上，有多少比例的微面法线朝向 H |
| 几何可见项 | Visibility / Vis | 双向都可见的微面比例，已含 1/(4·NoL·NoV) |
| 菲涅尔反射率 | Fresnel / F | 该角度下反射与折射的能量分配 |
| 能量守恒漫反射 | energy-conserving diffuse | (1−F)·albedo/π，反射掉的部分不能再算给漫反射 |
| 单散射 / 多散射 | single / multiple scattering | 微面间多次弹射的能量，标准模型漏掉，约 30–40% |
| 前向散射 | forward scattering | 光穿过薄介质后沿入射方向集中的透射 |

---

文档随代码演进；若 `sky_lighting.hlsli` 的常量或分支调整，请同步更新第三、四节。