# Sand Lab — معماری فنی

## نمای کلی

Sand Lab از سه مسیر مستقل اما هماهنگ تشکیل شده است:

1. **SandWorld / DEM:** وضعیت ماده و حرکت واحدهای فیزیکی را نگه می‌دارد.
2. **Adaptive LOD:** نزدیک ابزار، واحد درشت را به هشت واحد ریز تبدیل می‌کند و پس از آرام‌شدن، در صورت حفظ معیارهای هندسی/سرعت دوباره ادغام می‌کند.
3. **SandRenderer:** دانه‌های قابل مشاهده را از وضعیت فیزیک تولید می‌کند و با یک مش مشترکِ چندوجهی و نامنظم، کشیدگی/چرخش مستقل و Instance Buffer در GPU رسم می‌کند.

Jolt برای اجسام صلب عمومی موتور باقی مانده است؛ حل‌گر اختصاصی شن عمداً مستقل است و هنوز انتقال نیرو به/از Jolt پیاده‌سازی نشده است.

## داده‌ها

- `SandParticle`: شناسه، خانواده، والد، موقعیت، سرعت خطی/زاویه‌ای، شعاع، جرم و سطح LOD.
- `SandVisualParticle`: نمونهٔ صرفاً نمایشی؛ در حل‌گر برخورد شرکت ندارد.
- `SandMaterial`: شعاع و جرم واحد درشت، مدول یانگ، نسبت پواسون، ضریب بازگشت، اصطکاک ایستایی/لغزشی/غلتشی و میرایی تماس.
- `SandWind`: جهت، سرعت، gust و وضعیت روشن/خاموش.
- `SandToolState`: موقعیت و پارامترهای ابزار.

هر واحد درشت اولیه نمایندهٔ حجم هشت دانهٔ ریز است. در LOD فیزیکی ریز، آن واحد به هشت فرزند با شعاع نصف و جرم یک‌هشتم تبدیل می‌شود. در تبدیل، جرم، مرکز جرم و تکانهٔ خطی حفظ می‌شوند؛ توزیع سرعت و سرعت زاویه‌ای فرزندان طوری تنظیم می‌شود که تکانهٔ زاویه‌ای نیز تا حد مدل کره‌ای حفظ شود.

## حل‌گر DEM

- گام بیرونی محدود با هشت زیرگام داخلی برای کاهش نفوذ و بهبود پایداری تماس.
- Spatial Hash سه‌بعدی؛ گسترهٔ جست‌وجوی همسایه با بزرگ‌ترین شعاع فعال تنظیم می‌شود.
- نیروی نرمال غیرخطی Hertz: `Fn = (4/3) E* sqrt(R*) delta^(3/2)` همراه با میرایی وابسته به ضریب بازگشت.
- اصطکاک مماسی Mindlin-inspired با حافظهٔ جابه‌جایی برشی هر جفت تماس و محدودیت Coulomb برای اصطکاک ایستایی/لغزشی.
- سرعت نقطهٔ تماس از سرعت خطی به‌علاوهٔ `omega × r` محاسبه می‌شود؛ اصطکاک مماسی گشتاور ایجاد می‌کند.
- مقاومت غلتشی با گشتاور مخالف حرکت زاویه‌ای نسبی مدل شده است.
- تماس کف نیز از مدل Hertz-Mindlin-inspired استفاده می‌کند.
- تکانهٔ خطی و زاویه‌ای در ضربهٔ خارج از مرکز و refinement آزمایش می‌شوند.

این یک DEM سبک و Hertz-Mindlin-inspired است، نه حل‌گر صنعتیِ کالیبره‌شده. سطح تماس، تاریخچهٔ مماسی، گام زمانی و پارامترهای ماده هنوز باید با آزمایش angle of repose، آزمون سقوط/ضربه و داده‌های مرجع اعتبارسنجی شوند. ذرات فیزیکی فعلی همچنان کره‌های معادل‌اند؛ شکل نامنظم فعلاً در لایهٔ رندر اعمال شده است.

## LOD تطبیقی

در زمان ضربه یا جاروب ابزار، ذرات در محدودهٔ اثر ابزار از LOD درشت به هشت فرزند ریز تبدیل می‌شوند. هنگام ادغام، تنها خانواده‌ای پذیرفته می‌شود که هر هشت فرزند را داشته باشد، پراکندگی مکانی و اختلاف سرعتشان از حد تعیین‌شده کمتر باشد و به ابزار نزدیک نباشند.

این نسخه دو سطح فیزیکی (درشت/ریز) دارد و لایهٔ سومِ نمایشی مستقل است. هنوز far-field continuum/chunk aggregation و LOD مبتنی بر فاصلهٔ دوربین پیاده‌سازی نشده است.

## باد و ابزار

باد به دانه‌های در معرض سطح، درگ وابسته به سرعت نسبی هوا و دانه اعمال می‌کند. gust به‌صورت تابع زمانی نرم تغییر می‌کند؛ این مدل جریان هوای CFD نیست.

- کلیک چپ: ضربهٔ موضعی.
- کشیدن کلیک چپ: جاروب/هل‌دادن دانه‌ها روی مسیر ابزار.
- کلید 1: بیل.
- کلید 2: کوبه.
- B: روشن/خاموش کردن باد.
- کلیدهای [ و ]: کم/زیاد کردن سرعت باد.
- N: چرخاندن جهت باد.

تعامل ابزار در این نسخه مستقیماً به حل‌گر شن impulse می‌دهد؛ ابزار هنوز یک rigid body متحرکِ متصل به Jolt نیست. میدان هوای سه‌بعدی، بلندشدن و انتقال فیزیکی گردوغبار و نمایش ابر حجمی آن نیز هنوز اضافه نشده‌اند.

## رندر و متریال

- SDL GPU با درایور Vulkan و SPIR-V.
- مش مشترک دانه از یک UV sphere کم‌تراکم تغییرشکل‌یافته ساخته می‌شود؛ وجه‌های تخت، نسبت ابعاد نامنظم و چرخش مستقل ظاهر دانه‌ها را از توپ صاف جدا می‌کند.
- همهٔ دانه‌های دیداری با GPU Instancing رسم می‌شوند.
- منابع CC0 از Poly Haven DenseSand و ambientCG Ground061 خوانده می‌شوند.
- فایل‌های JPG منبع Albedo و NormalGL زمین و شن 8K هستند؛ در زمان بارگذاری با box filter به حداکثر 4K کاهش می‌یابند. Roughness نیز برای کنترل VRAM به 2K کاهش می‌یابد.
- Mipmap chain در زمان بارگذاری ساخته می‌شود؛ sampler از Linear filtering و Anisotropy 8x استفاده می‌کند.
- شیدر دارای normal mapping و نورپردازی مستقیم PBR با GGX / Smith / Schlick است.

IBL، shadow maps، استفاده از AO/height/displacement در شیدر، tessellation، culling پیشرفته و GPU-driven simulation هنوز وجود ندارند. کیفیت بصری باید با مشاهدهٔ فریم واقعی ارزیابی شود؛ صرف موفقیت در بارگذاری تکسچر تأیید کیفیت تصویر نیست.

## زمین و محدوده

- صفحهٔ نمایشی 34×34 واحد.
- حل‌گر شن کف y=0 و محدودهٔ افقی محدود دارد.
- تپهٔ آزمایشی مخروطی کوچک از واحدهای درشت چیده می‌شود.

## آزمون‌ها

`YourWorldSandSimulation` ساخت تپه، refinement هشت‌به‌یک، حفظ جرم، انتقال تکانه در ضربهٔ خارج از مرکز و هنگام refinement، حدود پارامترهای Hertz-Mindlin-inspired، محدودیت سرعت/ارتفاع، متناهی‌ماندن انرژی و کنترل باد را می‌آزماید.

این صحنه یک نمونهٔ آزمایشگاهی قابل تعامل است؛ اعتبارسنجی علمی angle of repose، چگالی بسته‌بندی، نرخ ریزش و تطابق با دادهٔ آزمایشگاهی هنوز در نقشهٔ راه قرار دارد.


## December 2026 scene and physics update

- The rendered contact plane is level at **y = 0**, matching the DEM floor and the top of the solid 29 x 29 foundation. The textured ground footprint is 28 x 28.
- Tool placement and screen picking now use the same world coordinate convention. Pointer rays test conservative ellipsoid bounds first and fall back to the ground plane, so interaction targets the visible dune surface instead of an arbitrary elevated plane.
- Camera orbit is constrained to avoid pole flips, uses the current window aspect ratio, supports mouse-wheel zoom, right-button orbit and middle-button pan, and starts framed around the dune.
- Physical DEM refinement now has three levels: coarse -> medium -> fine, with 8:1 splits at each transition. Quiet sibling sets can coarsen back through their immediate parent. Total physical particle count is capped at 2,048 and visual instances at 32,000 to limit CPU/GPU load.
- The contact model remains Hertz-normal / Mindlin-inspired tangential friction with angular velocity, contact torque, rolling resistance, gravity and approximate wind drag. It is not a calibrated industrial DEM solver.
- **Known limitations:** physical grains are now oriented, volume-preserving ellipsoids with tensor inertia, but contact is still a support-radius approximation along the centre-to-centre axis, not exact general ellipsoid or polygonal/clump DEM. Calibration against angle-of-repose and bulk-density measurements, and full two-way Jolt coupling remain future work.
