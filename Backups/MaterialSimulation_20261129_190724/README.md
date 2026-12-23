# Your World Engine — Interactive Sandbox 0.5.0

Your World Engine یک موتور بازی‌سازی ماژولار C++20 است. این نسخه فیزیک Box2D را به World اصلی متصل می‌کند و Sandbox قابل تعامل برای ساخت، انتخاب و ویرایش آبجکت‌ها فراهم می‌کند.

## وضعیت این نسخه

- Renderer2D اختصاصی به‌عنوان API موتور، با Backend فعلی SDL3
- World2D و GameObject2D با شناسه مستقل
- Circle و Box Collider
- Box2D 3.2.0 پشت لایه PhysicsWorld2D
- Static و Dynamic و Kinematic body definition
- جرم، اصطکاک، بازگشت، گرانش و چرخش
- Fixed timestep برابر 1/120 ثانیه
- Drag پایدار: جسم هنگام نگه‌داشتن ماوس موقتاً Kinematic می‌شود و پس از رهاسازی به Dynamic برمی‌گردد
- ساخت و حذف آبجکت در زمان اجرا
- Inspector ساده داخل پنجره
- نمایش Debug AABB
- Pause، Single Step و Reset

## معماری

- `Engine/include/YourWorld`: API عمومی موتور
- `Engine/src/Core`: چرخه اجرا و هماهنگی سیستم‌ها
- `Engine/src/Platform`: پنجره و تبدیل ورودی SDL به رویدادهای موتور
- `Engine/src/Renderer`: رسم اشکال، جعبه چرخیده و متن Debug
- `Engine/src/World`: World2D و GameObjectها
- `Engine/src/Physics`: اتصال World به Box2D
- `Game/Sandbox`: برنامه آزمایشی تعاملی
- `Tests/Physics`: تست رگرسیون و یکپارچگی

## وابستگی‌های متن‌باز

- SDL3، نسخه پین‌شده `release-3.4.20`
- Box2D، نسخه پین‌شده `v3.2.0`

CMake با FetchContent آن‌ها را در `Build/_deps` دریافت و کامپایل می‌کند. نوع‌های SDL و Box2D در API عمومی موتور افشا نمی‌شوند.

## واحدها

مختصات و اندازه اشیای Sandbox برحسب پیکسل هستند. حل‌گر فیزیک از متر، کیلوگرم و ثانیه استفاده می‌کند. مقیاس فعلی 100 پیکسل برابر یک متر است. گرانش پیش‌فرض 980 پیکسل بر مجذور ثانیه (تقریباً 9.8 متر بر مجذور ثانیه) است.

## کنترل‌های Sandbox

| ورودی | عملکرد |
|---|---|
| کلیک چپ روی جسم | انتخاب جسم |
| کشیدن با کلیک چپ | جابه‌جایی جسم دینامیکی |
| کلیک چپ روی فضای خالی | ایجاد جسم از نوع انتخاب‌شده |
| کلیک راست روی جسم | حذف جسم |
| 1 | انتخاب ابزار ایجاد توپ |
| 2 | انتخاب ابزار ایجاد جعبه |
| Delete / Backspace | حذف جسم انتخاب‌شده |
| Space | توقف / ادامه شبیه‌سازی |
| N در حالت توقف | اجرای یک گام فیزیک |
| G | روشن / خاموش کردن گرانش |
| R | بازنشانی صحنه |
| F1 | نمایش / مخفی کردن AABBهای Debug |
| Q | لغو انتخاب |
| - و = | کاهش / افزایش جرم جسم انتخاب‌شده |
| [ و ] | کاهش / افزایش اصطکاک |
| , و . | کاهش / افزایش ضریب بازگشت |
| بستن پنجره | خروج |

یادداشت: Drag با ماوس ابزار ویرایش صحنه است؛ جسم تا زمان نگه‌داشتن کلیک در حالت Kinematic قرار می‌گیرد، بنابراین گرانش آن را پایین نمی‌کشد. با رهاکردن کلیک دوباره Dynamic می‌شود و شبیه‌سازی فیزیکی ادامه پیدا می‌کند.

## Build و تست

از PowerShell:

```powershell
cmake -S "E:\World Engine" -B "E:\World Engine\Build" -G "Visual Studio 18 2026" -A x64
cmake --build "E:\World Engine\Build" --config Debug --parallel
ctest --test-dir "E:\World Engine\Build" -C Debug --output-on-failure
& "E:\World Engine\Build\bin\Debug\YourWorldSandbox.exe"
```

## تست‌های خودکار

- `YourWorldPhysicsRegression`: برخورد توپ/جعبه با زمین و پایداری سه جعبه روی هم در Backend.
- `YourWorldWorldPhysicsIntegration`: همگام‌سازی GameObject، تماس دایره، پایداری Stack، ویرایش Transform/Velocity/Mass/Material، Drag پیش از ثبت فیزیکی، ماندگاری حالت Kinematic و بازگشت به Dynamic پس از رهاسازی.

## محدودیت‌های نسخه 0.5

- Inspector یک پنل Debug ساده است، نه ویرایشگر Dockable.
- Drag فعلی از تغییر نوع موقت بدنه به Kinematic استفاده می‌کند؛ Mouse Joint فنری و تعامل مبتنی بر نیرو برای نسخه‌های بعدی قابل افزودن است.
- ابزار دوربین Pan/Zoom و ذخیره/بارگذاری صحنه هنوز ساخته نشده‌اند.
- Renderer سه‌بعدی و DEM سه‌بعدی هنوز در نقشه راه هستند.
- Audio در محدوده این نسخه نیست.
