# QUGUI

基于 **Dear ImGui (v1.93.2 WIP)** 底层重构并开源的现代 C++ UI 框架。

在保留 Dear ImGui 原生即时模式易用性与零依赖架构的前提下，从底层重写渲染管线、几何曲线、弹性动效与触摸手势系统，将 **GPU 实时光学液态玻璃（Optical Liquid Glass）**、**G2 连续曲率圆角**、**文件夹式标签栏**、**大标题收缩** 以及 **原生级移动端惯性手势** 引入 C++ UI 开发。

如需在桌面端或 Android 端直接体验现代光学质感与流畅交互，可前往 **[Releases](https://github.com/wwuunie/QUGUI/releases)** 下载免安装 Windows 成品直接运行，欢迎提 Issue 或 PR。

---

## 视觉预览

| 光学液态玻璃 / 控件动效 / 移动端适配 | 文件夹式标签栏（240ms / 420ms 非对称弹性） | 大标题收缩（6 段渐进模糊 / 液态玻璃胶囊） |
| :---: | :---: | :---: |
| ![QUGUI Showcase](docs/preview_showcase.png) | ![Folder TabBar](docs/preview_folder_tabs.png) | ![Collapsing Large Title](docs/preview_large_title.png) |

---

## 核心特性

### 1. GPU 实时光学液态玻璃（DX11 / OpenGL3 & ES3 / Vulkan 全后端同步）
- **35-tap 3 环高斯磨砂**：消除稀疏采样噪点与重影，通透均匀。
- **真实 Snell 折射凸透镜 + 边缘色散**：内部像素保持严格静止清晰，弯曲倒角边缘呈现向内光学折射、RGB 色散、实时环境光边缘焦散与菲涅尔高光。
- **三大图形后端一致**：完整实现 DirectX 11 (HLSL)、OpenGL 3 / GLES 3 (GLSL) 与 Vulkan (SPIR-V，兼容 `IMGUI_IMPL_VULKAN_NO_PROTOTYPES` / Android Volk)；Vulkan 采用渲染中段 Pause-Copy-Resume 实时抓帧，彻底杜绝自折射反馈过曝。
- **C2 液态粘连（Metaball Fusion）**：通过 `BeginLiquidAdhesion()` / `EndLiquidAdhesion()` 在 GPU 着色器内对最多 8 个相邻控件做实时 `sminCubic` 液态融合。

### 2. G2 连续曲率超椭圆圆角（Continuous Curvature）
- 全套窗口、弹窗、卡片、按钮、滑块、进度条、标签栏与四角外包缩放弧均采用 Lamé 超椭圆 G2 连续曲率圆角（由 `ImGuiStyle::CornerSmoothing` 控制），消除圆弧与直边交界处的曲率跳变。

### 3. 内置于 ImGui 核心层的现代组件与动效
- **文件夹式标签栏（原地改造 `BeginTabBar` / `BeginTabItem`）**：保留所有原生功能；文字位置固定，选中项顶部 G2 圆角、两侧笔直、底部零缝隙接入内容区，左右底槽块做凹角磨圆；按选中项实际小数边界计算两块宽度，向右切采用 `右 240ms / 左 420ms`（向左互换）非对称缓动，下方页面随标签实时视觉中心联动滑动。
- **大标题收缩 API（`CollapsingLargeTitle` / `BeginCollapsingLargeTitle`）**：可直接用于任意可滚动窗口、子区域或抽屉；滚动时大标题平滑缩入顶部悬浮栏，支持居中 / 左对齐、6 段渐进高斯模糊或光学液态玻璃胶囊、副标题渐隐、下拉弹性放大、右上角固定按钮与点击回顶。
- **原生悬浮层（`BeginFloating` / `FloatingCircleButton` / `FloatingPillButton`）**：零外框、间隙穿透点击与滚轮、0 帧跟随宿主拖拽缩放、免疫宿主滚动。
- **抽屉与液态玻璃弹窗**：`BeginDrawer` 支持渐进模糊顶栏、手势下拉关闭与可配置弹出比例；`BeginPopupModal` 默认升级为毛玻璃圆角卡片，支持“从触发点展开、关闭返回触发点”。
- **导航栏、胶囊开关与窗口动效**：内置 iOS 26 风格胶囊开关（`ToggleSwitch` / `Toggle` / `ToggleSwitchFlags`，支持点击与水平拖拽切换、静止纯白胶囊按压光学液态化与 `AlignRight` 设置行布局）、`SegmentedRadio`、带角标的 `NavBar` / `FloatingNavBar`、macOS 神奇效果最小化/还原（`SetWindowGenieMinimized`）、标题栏自定义控件（`BeginTitleBar` / `EndTitleBar`）与开箱即用的 `BeginMacWindow`。
- **控件/文字扭曲与字号自适应测量**：支持 `PushFx` / `PushWarp`（含点击逆映射）、文字斜体/渐变/描边/阴影/逐字动画，并提供脱离 `PushFont` 的字号精确测量 API（`CalcTextWidth` / `CalcTextSizeEx` / `MeasureTextMetrics`）。

### 4. 移动端触摸手势、惯性滚动与 HiDPI 自适应
- **原生级触摸滑页**：Android / iOS 默认启用 `TouchMode`（亦可调用 `SetTouchInputMode(true)` 开启）；在可滚动窗口内容区任意位置直接拖指即可 1:1 滚动页面，内置 8 样本 `VelocityTracker` 惯性滑行、主轴锁定与顶部/底部橡皮筋回弹；拖动标题栏仍正常移动窗口。
- **手势优先级隔离**：四角外包圆与窗口外侧边缘缩放热区采用非对称设计，与页面滑块几何零重叠，拖拽过程杜绝滑块或页面滚动抢占焦点。
- **多端自适应缩放**：通过 `FxGetUiScale()` 与 `ApplyResponsiveUiScale()` 兼顾 PC 紧凑密度与高分手机显示比例，运行时切换深/浅主题保持窗口与控件尺寸零漂移。

---

## 快速体验（免编译）

前往 **[Releases](https://github.com/wwuunie/QUGUI/releases)** 下载 `QUGUI-v1.0.0-win64-demo.zip`，解压后双击运行（已静态链接运行库，无额外运行时依赖）：

- `example_win32_directx11.exe` —— DirectX 11 后端（Windows 推荐）
- `example_win32_opengl3.exe` —— OpenGL 3 后端
- `example_win32_vulkan.exe` —— Vulkan 后端（需显卡驱动支持 Vulkan）

---

## 新增底层 API 示例

### iOS 26 风格胶囊开关
```cpp
static bool wifi = true, glass = true;
ImGui::ToggleSwitch("Wi-Fi", &wifi, ImGuiToggleFlags_AlignRight);
ImGui::Toggle("Liquid Glass", &glass, ImGuiToggleFlags_AlignRight | ImGuiToggleFlags_AccentTheme);
```

### 大标题收缩
```cpp
// 一行调用
ImGui::CollapsingLargeTitle("Display & Optics", "Scroll down to collapse smoothly");

// 带右上角固定按钮与悬浮液态玻璃胶囊
ImGuiLargeTitleSpec spec;
spec.Flags = ImGuiLargeTitleFlags_CenterCollapsed
           | ImGuiLargeTitleFlags_LiquidGlassPill
           | ImGuiLargeTitleFlags_ClickToScrollTop;
if (ImGui::BeginCollapsingLargeTitle("Display & Optics", "Subtitle", &spec))
{
    if (ImGui::SmallButton("Done")) { /* 固定在顶栏右侧 */ }
    ImGui::EndCollapsingLargeTitle();
}
```

### 字号自适应文本测量
```cpp
float w = ImGui::CalcTextWidth("Hello QUGUI", 32.0f);
ImVec2 sz = ImGui::CalcTextSizeEx("Multi-line text##hidden", 24.0f, nullptr, nullptr, true, 220.0f);
ImGuiTextMetrics m = ImGui::MeasureTextMetrics("123", 32.0f); // 含精确字形墨迹框 InkMin/InkMax/InkSize
```

### 悬浮控件与液态粘连
```cpp
if (ImGui::BeginFloating("QuickBar", ImGuiFloatingAnchor_BottomLeft, ImVec2(16, 16)))
{
    ImGui::BeginLiquidAdhesion(18.0f, ImGuiLiquidAdhesionFlags_LiquidGlass);
    ImGui::FloatingPillButton("Copy");  ImGui::SameLine(0, 10.0f);
    ImGui::FloatingPillButton("Save");  ImGui::SameLine(0, 10.0f);
    ImGui::FloatingPillButton("Share", ImVec2(0, 0), true);
    ImGui::EndLiquidAdhesion();
    ImGui::EndFloating();
}
```

---

## 从源码构建（Windows）

依赖：CMake >= 3.16、C++17 编译器（MinGW-w64 或 MSVC）。仓库已内置 Khronos Vulkan 头文件，无需安装完整 Vulkan SDK 即可编译三大后端。

```powershell
powershell -ExecutionPolicy Bypass -File .\build.ps1 -Config Release -Target all
```

产物输出在 `build/release/bin/`。

---

## 目录结构

```text
QUGUI/
├── CMakeLists.txt           # CMake 构建脚本（imgui 静态库 + DX11 / OpenGL3 / Vulkan 示例）
├── build.ps1 / build.bat    # Windows 一键构建脚本
├── third_party/
│   └── vulkan_headers/      # 内置 Khronos Vulkan 头文件
├── docs/                    # README 展示截图
└── imgui/                   # 改造后的 Dear ImGui 核心源码
    ├── imgui_fx.cpp         # 光学液态玻璃、G2 曲线、物理弹簧、手势与扩展控件核心实现
    ├── backends/            # DX11 / OpenGL3 / Vulkan (含 SPIR-V) / Win32 / Android 后端
    └── examples/            # DirectX 11 / OpenGL 3 / Vulkan 演示工程
```

---

## 致谢与协议

- 基于 [Dear ImGui](https://github.com/ocornut/imgui)（MIT License）开发。
- 本项目采用 **MIT License** 完全开源，详见 [`LICENSE`](LICENSE) 与 [`imgui/LICENSE.txt`](imgui/LICENSE.txt)。
