# Your World Engine — Vulkan 3D + Sand Lab

Your World Engine یک موتور C++20 است. مسیر پیش‌فرض اجرا محیط **Sand Lab** است: SDL3 پنجره و ورودی را مدیریت می‌کند، SDL GPU با درایور صریح Vulkan رندر را انجام می‌دهد، Jolt برای فیزیک عمومی اجسام صلب باقی مانده و زیرسیستم شن با یک حل‌گر DEM اختصاصی و مستقل اجرا می‌شود.

## Sand Lab

### معماری شبیه‌سازی
- `SandWorld` مستقل از Jolt برای فیزیک دانه‌ای
- `SandParticle` با موقعیت، سرعت خطی/زاویه‌ای، جرم، شعاع، شناسهٔ خانواده و LOD
- واحد درشت نمایندهٔ حجم هشت دانهٔ ریز است.
- refinement تطبیقی در محدودهٔ ابزار: تبدیل یک واحد درشت به هشت فرزند با نصف شعاع و یک‌هشتم جرم
- coarsening خانواده‌های آرام و فشرده با انتقال جرم، مرکز جرم و تکانهٔ خطی/زاویه‌ای
- Spatial Hash سه‌بعدی برای همسایه‌یابی موضعی
- تماس نرمال غیرخطی Hertz با میرایی وابسته به ضریب بازگشت
- اصطکاک مماسی Mindlin-inspired با حافظهٔ تماس و محدودیت اصطکاک Coulomb
- سرعت مماسی نقطهٔ تماس با لحاظ سرعت زاویه‌ای؛ گشتاور اصطکاک و مقاومت غلتشی
- هشت زیرگام حل در هر گام بیرونی، تماس کف، گرانش و درگ باد
- `SandMaterial` برای تنظیم مدول یانگ، نسبت پواسون، بازگشت، اصطکاک ایستایی/لغزشی/غلتشی و میرایی
- باد دارای gust، سرعت و جهت قابل تنظیم
- کلیک و کشیدن ابزار مستقیماً به حل‌گر شن ضربه و جاروب وارد می‌کند.

مدل فعلی Hertz-Mindlin-inspired است، نه حل‌گر صنعتیِ کالیبره‌شده. ذرات فیزیکی هنوز کره‌های معادل‌اند؛ شکل نامنظم فعلاً در لایهٔ رندر اعمال شده است. این نسخه دو سطح فیزیکی (درشت/ریز) به‌علاوهٔ دانه‌های نمایشی مستقل دارد. تجمیع continuum دوردست و LOD بر اساس فاصلهٔ دوربین هنوز در نقشهٔ راه است.

### رندر و تکسچر
- SandRenderer با GPU Instancing و مش مشترک دانهٔ چندوجهی و نامنظم با چرخش/کشیدگی مستقل
- تکسچرهای CC0 از Poly Haven DenseSand و ambientCG Ground061
- Albedo، NormalGL و Roughness برای شن و زمین
- منابع JPG اصلی 8K؛ runtime Albedo/Normal با فیلتر box به 4K و Roughness به 2K کاهش می‌یابد تا در بودجهٔ VRAM کارت 4GB جا شود
- Mipmap chain، Linear filtering و Anisotropy 8x
- Normal Mapping و نورپردازی مستقیم PBR بر پایهٔ GGX / Smith / Schlick
- زمین 34×34 واحد و یک تپهٔ شن کوچک در مرکز محیط

IBL، shadow maps، AO/height/displacement، شکل غیرکروی در برخورد فیزیکی، CFD باد و ابر حجمی گردوغبار هنوز کامل نشده‌اند.

### کنترل‌های Sand Lab

| ورودی | عملکرد |
|---|---|
| کلیک چپ | ضربه به شن با ابزار انتخاب‌شده |
| کلیک چپ + کشیدن | جاروب/هل‌دادن شن در مسیر ابزار |
| 1 | انتخاب بیل |
| 2 | انتخاب کوبه |
| راست‌کلیک + کشیدن | چرخاندن دوربین |
| چرخ ماوس | Zoom |
| B | روشن / خاموش کردن باد |
| [ / ] | کاهش / افزایش سرعت باد |
| N | چرخاندن جهت باد |
| Space | توقف / ادامهٔ شبیه‌سازی |
| R | بازنشانی دوربین |
| WASD | جابه‌جایی هدف دوربین |
| Q / E | پایین / بالا بردن هدف دوربین |
| - / = | دور / نزدیک کردن دوربین |

جزئیات معماری و محدودیت‌های فعلی: `Docs/SandLabArchitecture.md`.

## هستهٔ 3D
- SDL3 window/event layer
- SDL GPU با درخواست و بررسی صریح Vulkan backend
- SPIR-V shaders کامپایل‌شده با Vulkan SDK و glslc
- GPU vertex/instance buffers، command buffers، swapchain و depth texture
- `Vec3`، `Mat4`، `Transform3D`، `Camera3D`، `GameObject3D` و `World3D`
- Jolt Physics 5.7.0 برای Box/Sphere colliders و Dynamic/Static/Kinematic bodies
- Box2D و زیرسیستم‌های دوبعدی برای سازگاری حفظ شده‌اند.

## Build و تست

Vulkan SDK در این سیستم:

    E:\SDKs\VulkanSDK-1.4.363.1

Build از PowerShell:

    $env:VULKAN_SDK = "E:\SDKs\VulkanSDK-1.4.363.1"
    cmake -S "E:\World Engine" -B "E:\World Engine\Build" -G "Visual Studio 18 2026" -A x64 -DYW_GLSLC_EXECUTABLE="E:/SDKs/VulkanSDK-1.4.363.1/Bin/glslc.exe"
    cmake --build "E:\World Engine\Build" --config Release --parallel 1
    ctest --test-dir "E:\World Engine\Build" -C Release --output-on-failure

خروجی اصلی:

    E:\World Engine\Build\bin\Release\YourWorldSandbox.exe

## تست‌ها
- `YourWorldPhysicsRegression`: تست‌های Box2D legacy
- `YourWorldWorldPhysicsIntegration`: یکپارچگی World2D/فیزیک قدیمی
- `YourWorldMaterialSimulation`: رگرسیون DEM batch، آب و مواد 2D
- `YourWorldMath3D`: Vec3، Mat4، Projection، Transform3D، Mesh3D و World3D
- `YourWorldPhysics3D`: سقوط، تماس، استقرار و همگام‌سازی Jolt
- `YourWorldSandSimulation`: تپه، LOD هشت‌به‌یک، حفظ جرم و تکانه، پایداری، ضربهٔ خارج از مرکز و باد

آخرین اجرای Release CTest: **6/6 passed**. اجرای Vulkan نیز شش نقشهٔ منبع را بارگذاری کرد و صحنه را با موفقیت راه‌اندازی کرد؛ وضوح runtime برای کنترل حافظه 4K/2K است.

## گام‌های بعدی
- کالیبراسیون DEM با angle of repose، density، settling و impact آزمایشگاهی
- شکل‌های غیرکروی در فیزیک تماس
- coupling واقعی SandWorld با rigid bodies و سطوح متحرک Jolt
- ابر حجمی گردوغبار و میدان هوای سه‌بعدی
- far-field chunk aggregation و LOD سه‌سطحی بر اساس فاصله/تعامل
- IBL، سایه‌ها و displacement/height rendering
- benchmark کنترل‌شدهٔ CPU/GPU/VRAM روی RTX 3050 Ti Laptop GPU

## ساختار اصلی

    Engine/include/YourWorld/Sand/
      SandMaterial.hpp
      SandWorld.hpp
    Engine/src/Sand/
      SandWorld.cpp
    Engine/include/YourWorld/Renderer/
      Renderer3D.hpp
    Engine/src/Renderer/
      Renderer3D.cpp
    Assets/Shaders/
      sand_instanced.vert
      sand_pbr.frag
    Tests/Sand/
      SandSimulationTests.cpp
