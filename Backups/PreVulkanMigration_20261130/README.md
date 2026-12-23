# Your World Engine — 3D Core Foundation 0.9.0

Your World Engine یک موتور C++20 است. نسخهٔ 0.9 مسیر اجرای اصلی را از رندر دوبعدی SDL به یک هستهٔ رندر سه‌بعدی مبتنی بر OpenGL 3.3 Core منتقل می‌کند. پنجره و مدیریت رویداد همچنان توسط SDL3 انجام می‌شوند؛ رندر مش‌ها، دوربین پرسپکتیو و تست عمق مستقیماً روی GPU اجرا می‌شوند.

## قابلیت‌های پیاده‌سازی‌شده در هستهٔ 3D

- Renderer3D مستقل با OpenGL 3.3 Core و بارگذاری توابع از طریق SDL_GL_GetProcAddress
- VAO/VBO/EBO برای نگه‌داری هندسه روی GPU
- Depth Buffer و Perspective Projection
- ریاضیات پایهٔ سه‌بعدی: Vec3 و Mat4 با ترتیب ستونی سازگار با OpenGL
- Transform3D با موقعیت، چرخش Euler و مقیاس
- Camera3D با View و Projection Matrix
- Mesh3D با Primitiveهای Cube، Plane و UV Sphere
- World3D و GameObject3D برای نگه‌داری اشیای صحنه
- Material3D با رنگ پایه، Roughness و Metallic
- شیدر نورپردازی جهت‌دار ساده؛ این مرحله هنوز PBR کامل نیست
- کنترل دوربین با ماوس و صفحه‌کلید
- Application API جدید با callback رندر Renderer3D

## کنترل‌های صحنهٔ 3D

| ورودی | عملکرد |
|---|---|
| راست‌کلیک + کشیدن ماوس | چرخاندن دوربین حول هدف |
| چرخ ماوس | نزدیک / دور شدن |
| W / A / S / D | جابه‌جایی هدف دوربین روی صفحهٔ زمین |
| Q / E | پایین / بالا بردن هدف دوربین |
| - / = | کم / زیاد کردن فاصلهٔ دوربین |
| R | بازنشانی دوربین |
| Space | توقف / ادامهٔ چرخش مکعب نمایشی |

## وضعیت بخش‌های قدیمی 2D

ماژول‌های قبلی حذف نشده‌اند و در پروژه باقی مانده‌اند:
- Renderer2D مبتنی بر SDL3
- World2D و GameObject2D
- Box2D 3.2.0 adapter برای فیزیک صلب دوبعدی
- MaterialSimulation2D شامل DEM دوبعدی شن/خاک، آب PBF/SPH، میدان هوا و گرما/آتش

این ماژول‌ها هنوز به دنیای سه‌بعدی مهاجرت نکرده‌اند. صحنهٔ پیش‌فرض Engine اکنون سه‌بعدی است، اما شبیه‌سازی شن و حل‌گر فیزیک فعلی همچنان 2D هستند.

## کارهای باقی‌مانده برای 3D کامل

- PhysicsWorld3D و برخوردهای سه‌بعدی
- شبیه‌سازی دانه‌ای سه‌بعدی و DEM چندمقیاسی
- بارگذاری تکسچر GPU، Mipmaps و اتصال نقشه‌های Albedo/Normal/Roughness/Height/AO
- شیدر PBR واقعی، سایه‌ها و نورهای چندگانه
- سیستم Asset/Resource و واردکردن مدل
- ابزارهای صحنه، انتخاب اشیا و ویرایش Transform
- اعتبارسنجی تصویری و Benchmark روی سخت‌افزار هدف

## Build و تست

از PowerShell:

    cmake -S "E:\World Engine" -B "E:\World Engine\Build" -G "Visual Studio 18 2026" -A x64
    cmake --build "E:\World Engine\Build" --config Release --parallel 1
    ctest --test-dir "E:\World Engine\Build" -C Release --output-on-failure

تست جدید YourWorldMath3DTests ریاضیات برداری/ماتریسی، دوربین، Transform، تولید Primitive Mesh و World3D را پوشش می‌دهد.

## ساختار جدید

    Engine/include/YourWorld/
      Math/Vec3.hpp
      Math/Mat4.hpp
      Renderer/Camera3D.hpp
      Renderer/Material3D.hpp
      Renderer/Mesh3D.hpp
      Renderer/Renderer3D.hpp
      World/Transform3D.hpp
      World/GameObject3D.hpp
      World/World3D.hpp

    Engine/src/
      Renderer/Renderer3D.cpp
      Renderer/Mesh3D.cpp
      World/World3D.cpp
