/* «Әдістеме» беті: құрылымдық сызба, математикалық модель, алгоритмдер, көрсеткіштер. */
(function () {
  "use strict";
  const CARDS = [
    { t: "1. 4 дөңгелекті роботтың кинематикасы", h: `
      <p>Робот денесінің қозғалысы дифференциалды жетекті мобильді роботтың базалық моделімен сипатталады:</p>
      <div class="eq" data-tex="\\dot{x} = v\\cos\\theta,\\qquad \\dot{y} = v\\sin\\theta,\\qquad \\dot{\\theta} = \\omega"></div>
      <p>Төрт мотор екі жұпқа бөлінген: сол жақтың алдыңғы және артқы моторы L298N-нің бір каналына, оң жағы екінші каналына параллель қосылған (skid-steer, «танк» сияқты басқару). Бұрылғанда дөңгелектер жерде сырғанайды, сондықтан геометриялық жол ені орнына тиімді жол ені <i>b</i> = 17 см алынады:</p>
      <div class="eq" data-tex="v_L = v - \\frac{\\omega b}{2},\\qquad v_R = v + \\frac{\\omega b}{2},\\qquad u_{L,R} = \\operatorname{sign}(v_{L,R})\\left(d + (1-d)\\,\\frac{|v_{L,R}|}{v_{100}}\\right)"></div>
      <p>Мұндағы u — PWM үлесі, d — моторлар қозғала бастайтын PWM (өлі аймақ), v<sub>100</sub> — PWM 100% кездегі дөңгелек жылдамдығы (екеуі де сайттағы калибровкадан). Жылдамырақ жақтың дөңгелегі шектен аспауы керек, сондықтан жылдамдықтар кеңістігінде ромб тәрізді шектеу пайда болады:</p>
      <div class="eq" data-tex="|v| + |\\omega|\\,\\frac{b}{2} \\le v_{\\max} = 0.25\\ \\text{м/с}"></div>` },
    { t: "2. Радар: SG90 сервосындағы VL53L0X", h: `
      <p>Роботтың алдыңғы ортасында (центрден 12 см алда) SG90 сервосы тұр, оның үстінде VL53L0X лазерлік қашықтық датчигі (Time-of-Flight, 940 нм). Серво датчикті −60°…+60° аралығында 15° қадаммен ары-бері бұрады, әр бұрышта бір өлшем (20 Гц, толық айналым 0,8 с). Бір датчик 120° + 25° ≈ 145° секторды көреді. Ультрадыбыстан айырмашылығы — сәулесі тар (≈25°), өлшеу дәлдігі ±1…3 см, көру қашықтығы бөлмеде 1,2 м-ге дейін. Серво бұрышы ψ<sub>k</sub> роботтың бағытына қосылады, өлшенетін қашықтық — сәуле ішіндегі ең жақын бет:</p>
      <div class="eq" data-tex="\\alpha_k = \\theta + \\psi_k,\\qquad \\psi_k \\in \\{-60^\\circ, -45^\\circ, \\dots, +60^\\circ, \\dots, -45^\\circ\\}"></div>
      <div class="eq" data-tex="r = \\min_{|\\delta|\\le\\beta/2} \\rho(\\mathbf{o},\\ \\alpha+\\delta) + \\varepsilon,\\qquad \\beta = 25^\\circ,\\ \\ \\varepsilon\\sim\\mathcal{N}(0,\\,(1\\,\\text{см})^2)"></div>
      <ul>
        <li>Сәуле ені 25° болғандықтан, r қашықтықтағы доғаға үш нүкте қойылады (бет сәуленің қай жерінде екені белгісіз).</li>
        <li>Конустың кез келген сәулесі r қашықтықта картадағы бетке тиіп тұрса, бұл эхо белгілі кедергіден деп есептеліп, нүкте қойылмайды. Сәуленің «жайылып» кеткен жалған нүктелері осылай азаяды.</li>
        <li><b>Бос кеңістікті тазарту:</b> сәуле ішінде r-ден жақын тұрған ескі нүктелер өшіріледі. Осылай қозғалмалы нысанның ізі жойылады.</li>
        <li><b>Растау:</b> глобалды қайта жоспарлауға тек әртүрлі уақытта кемінде екі рет эхо келген нүктелер қолданылады (жалған эхоны сүзу).</li>
      </ul>` },
    { t: "3. Глобалды маршрут: A*", h: `
      <p>Белгілі карта 4 см торға бөлінеді, кедергілер роботтың радиусына кеңейтіледі. Маршрут құны кедергіге жақын ұяшықтар үшін өседі, сондықтан маршрут өткелдің ортасымен жүреді:</p>
      <div class="eq" data-tex="f(n) = g(n) + h(n),\\qquad g(n') = g(n) + c(n,n')\\,\\bigl(1 + 3\\,\\kappa(n')\\bigr)"></div>
      <p>Картада жоқ кедергі алдағы 0,6 м маршрутты жауып қалса немесе робот 6 с бойы алға жылжымаса, маршрут қайта есептеледі. Робот тұрып қалса, оны үш аймақты навигатор шешеді (8б-бөлім): 180° сканерлеп, ең бос бағытқа шығады.</p>` },
    { t: "4. DWA — Dynamic Window Approach", h: `
      <p>Әр басқару циклінде (dt = 0,1 с) жылдамдықтар кеңістігінен кандидаттар іріктеледі. Іріктеу аймағы үш жиынның қиылысы:</p>
      <div class="eq" data-tex="V_r = V_s \\cap V_d \\cap V_a,\\qquad V_d = \\bigl[v - a_v\\Delta t,\\ v + a_v\\Delta t\\bigr]\\times\\bigl[\\omega - a_\\omega\\Delta t,\\ \\omega + a_\\omega\\Delta t\\bigr]"></div>
      <div class="eq" data-tex="V_a = \\Bigl\\{(v,\\omega)\\ :\\ v \\le \\sqrt{2\\,d(v,\\omega)\\,a_v}\\Bigr\\}"></div>
      <p>Әр (v, ω) үшін 2 секундқа траектория болжанады да, мақсаттық функциясы бағаланады:</p>
      <div class="eq" data-tex="G(v,\\omega) = \\alpha\\,\\mathrm{heading} + \\beta\\,\\mathrm{dist} + \\gamma\\,\\mathrm{vel} - \\delta\\,\\mathrm{pathdist}"></div>
      <pre>for v in V_d, ω in V_d:
    if |v| + |ω|·b/2 > v_max: continue      # дөңгелек шектеуі
    траекторияны 2 с болжау
    d = кедергіге дейінгі ең аз қашықтық
    if d &lt; 0.02 or v &gt; √(2·d·a_v): continue
    G = α·heading + β·dist + γ·vel − δ·pathdist
таңдау: argmax G  →  (v*, ω*)</pre>` },
    { t: "5. TEB — Timed Elastic Band", h: `
      <p>Траектория роботтың n күйінен және олардың арасындағы уақыт аралықтарынан тұрады:</p>
      <div class="eq" data-tex="Q = \\{\\mathbf{s}_i\\}_{i=0}^{n},\\qquad \\tau = \\{\\Delta T_i\\}_{i=0}^{n-1},\\qquad \\min_{Q,\\tau}\\ \\sum_i \\Delta T_i + \\sum_k w_k f_k(Q,\\tau)"></div>
      <p>Таспа нүктелеріне үш «күш» әсер етеді: тегістік, кедергіден тебілу (кедергі t<sub>i</sub> уақыттағы болжамды орнында алынады) және глобалды маршрутқа тартылу:</p>
      <div class="eq" data-tex="\\mathbf{s}_i \\leftarrow \\mathbf{s}_i + \\eta\\Bigl[w_s\\Bigl(\\tfrac{\\mathbf{s}_{i-1}+\\mathbf{s}_{i+1}}{2}-\\mathbf{s}_i\\Bigr) + w_o\\,(d_{\\text{safe}}-d_i)^{+}\\,\\nabla d_i + w_p(\\mathbf{p}_i-\\mathbf{s}_i)\\Bigr]"></div>
      <p>Уақыт аралықтары жылдамдық профилінен табылады: дөңгелек шектеуі мен қисықтық бойынша v<sub>lim</sub>, содан кейін үдеу (алға өту) және тежелу (кері өту) шектеулері:</p>
      <div class="eq" data-tex="v_{i+1} \\le \\sqrt{v_i^2 + 2a_vL_i},\\qquad v_{\\lim} = \\frac{v_{\\max}}{1+\\kappa_i b/2},\\qquad \\Delta T_i = \\frac{2L_i}{v_i+v_{i+1}}"></div>
      <p>Бұл нұсқа толық TEB-тің (g2o графтық оптимизациясы) жеңілдетілген түрі: оптимизация градиенттік әдіспен, ал уақыт аралықтары аналитикалық түрде есептеледі.</p>` },
    { t: "6. Қауіпсіздік қабаты", h: `
      <p>Екі алгоритмнің де командасы шығар алдында 1,5 с алға тексеріледі. Болжанған траектория кедергіге тисе, 28 балама команданың ішінен ең қауіпсізі таңдалады. Бұл nav2-дағы «collision monitor» сияқты қабат. Ол екі алгоритмге бірдей қолданылады, сондықтан салыстыру әділ болады.</p>
      <div class="eq" data-tex="(v,\\omega)^{*} = \\arg\\max_{(v,\\omega)\\in C}\\Bigl[\\min\\bigl(d_{1.5}(v,\\omega),\\,0.05\\bigr) - 0.05\\,\\bigl\\|(v,\\omega)-(v,\\omega)_{\\text{cmd}}\\bigr\\|\\Bigr]"></div>` },
    { t: "7. Тиімділікті бағалау көрсеткіштері", h: `
      <div class="eq" data-tex="L = \\sum_{i=1}^{N-1}\\sqrt{(x_{i+1}-x_i)^2+(y_{i+1}-y_i)^2},\\qquad e_g = \\sqrt{(x_g-x_f)^2+(y_g-y_f)^2}"></div>
      <div class="eq" data-tex="d_{\\min} = \\min_{1\\le i\\le N} d_i,\\qquad R_s = \\frac{N_{\\text{success}}}{N_{\\text{total}}}\\cdot 100\\%,\\qquad \\eta_L = \\frac{L_{\\text{direct}}}{L_{\\text{actual}}}\\cdot 100\\%"></div>
      <div class="eq" data-tex="e_{tr} = \\frac{1}{N}\\sum_{i=1}^{N}\\min_j \\|\\mathbf{p}_i - \\mathbf{g}_j\\|,\\qquad S = \\frac{1}{T_m}\\sum_i |\\omega_{i}-\\omega_{i-1}|"></div>
      <p>Сонымен қатар T<sub>m</sub> (қозғалыс уақыты), t<sub>p</sub> (бір циклдегі жоспарлау уақыты) және N<sub>c</sub> (соқтығысу саны) есептеледі. Сәтті тапсырма: мақсатқа 6 см дәлдікпен соқтығыссыз жету.</p>` },
    { t: "8. DWA және TEB: салыстыру", h: `
      <table><thead><tr><th></th><th class="dwa">DWA</th><th class="teb">TEB</th></tr></thead><tbody>
      <tr><td>Іздеу кеңістігі</td><td>Жылдамдықтар (v, ω)</td><td>Траектория + уақыт</td></tr>
      <tr><td>Динамикалық кедергі</td><td>Болжау горизонты ішінде</td><td>Әр нүктенің уақыты бойынша</td></tr>
      <tr><td>Траектория тегістігі</td><td>Жақсы (кіші іріктеу қадамы)</td><td>Орташа (бағыттауыш реттегіш)</td></tr>
      <tr><td>Тар өткел</td><td>Жергілікті минимумға түсуі мүмкін</td><td>Таспа өткелге сығылады</td></tr>
      <tr><td>Есептеу</td><td>Кандидат саны × горизонт</td><td>Итерация × нүкте саны</td></tr>
      <tr><td>4WD-ге бейімдеу</td><td>Дөңгелек шектеуі V<sub>s</sub>-ке қосылды</td><td>Дөңгелек шектеуі v<sub>lim</sub>-ге қосылды</td></tr>
      </tbody></table>` },
    { t: "8б. Үш аймақты гибрид навигация", h: `
      <p>Нақты роботта DWA мен TEB жалғыз жұмыс істегенде жергілікті минимумға тұрып қалады, ал тар сәулелі радар мен одометрия қатесі мәселені күшейтеді. Сондықтан олардың үстіне шешім қабылдайтын қабат қосылды: DWA/TEB «қалай жүруді» шешеді, ал навигатор «қайда жүруді» шешеді. Роботтың алдындағы жол дәлізінде (ені = робот + 2 × 3 см) ең жақын кедергіге дейінгі қашықтық d<sub>F</sub> өлшенеді, аймақтар жылдамдыққа қарай өзгереді:</p>
      <div class="eq" data-tex="Z_1 = \\max(15\\ \\text{см},\\ 0.6\\,|v| + 5\\ \\text{см}),\\qquad Z_2 = 2Z_1,\\qquad Z_3 = Z_2 + 20\\ \\text{см}"></div>
      <table class="tbl"><tr><th>Күй</th><th>Шарты</th><th>Әрекеті</th></tr>
        <tr><td>ЕРКІН</td><td>d<sub>F</sub> &gt; Z<sub>3</sub></td><td>DWA/TEB A* маршрутымен</td></tr>
        <tr><td>БАЙҚАУ</td><td>Z<sub>2</sub> &lt; d<sub>F</sub> ≤ Z<sub>3</sub></td><td>картаға белгілеу, қозғалысын тексеру, баяулау</td></tr>
        <tr><td>АЙНАЛУ</td><td>тұрақты кедергі, Z<sub>1</sub> &lt; d<sub>F</sub> ≤ Z<sub>2</sub></td><td>5° қадаммен нысаналап сканерлеу → ені → жақ таңдау → A, B аралық мақсаттары → DWA/TEB</td></tr>
        <tr><td>ЖОЛ БЕРУ</td><td>TTC &lt; 3 с және CPA &lt; 30 см</td><td>DWA тоқтайды, TEB болжаммен баяу айналады; тоқтау да қауіпті болса қашады</td></tr>
        <tr><td>ТОҚТА–ІЗДЕ</td><td>d<sub>F</sub> ≤ Z<sub>1</sub> не 5 с ілгері жылжымады</td><td>180° сканерлеу → ең бос бағыт → бұрылу → 20–40 см жүру → қайта жоспарлау</td></tr>
        <tr><td>ШЕГІН</td><td>алдыңғы 180°-та бос бағыт жоқ</td><td>артқы HC-SR04-ке қарап шегіну (15 см шегі)</td></tr></table>
      <p>Қозғалмалы кедергі әр сканерлеуде (0,8 с) топтардың салыстыруымен анықталады: жаңа нүктелердің ескі нүктелерге дейінгі қашықтығының медианасы 5 см-ден асса және жылдамдық 0,09 м/с-тан асса, кедергі қозғалмалы деп белгіленеді. Соқтығысуға дейінгі уақыт және ең жақын өту қашықтығы:</p>
      <div class="eq" data-tex="t^{*} = -\\frac{\\mathbf{p}\\cdot\\mathbf{v}_{r}}{\\lVert\\mathbf{v}_{r}\\rVert^{2}},\\qquad \\text{CPA} = \\lVert \\mathbf{p} + \\mathbf{v}_{r}\\,t^{*} \\rVert - r_o - R"></div>
      <p>Қозғалмалы кедергінің болжанған орны DWA мен TEB-тің кедергі өрісіне қосылады: <i>d</i>(<b>x</b>, t) = ‖<b>x</b> − (<b>c</b> + <b>v</b>t)‖ − r. 5 с бойы орнынан жылжымаған кедергі «тұрақты» болып, жергілікті картаға жазылады және тек бос кеңістікті көргенде ғана өшеді.</p>
      <p><b>Кедергінің өлшемі.</b> Бір кедергіге жататын барлық нүктелер (әр түрлі бұрыштан көрілген) жиналып, PCA арқылы бағдарланған тіктөртбұрыш есептеледі. Сәуленің ені β әр жиекті r·tan(β/2)-ге «жайып» жібереді, сондықтан көру бағытына перпендикуляр осьтен түзету алынады:</p>
      <div class="eq" data-tex="W = (b_{\\max} - b_{\\min}) - 2\\,\\bar r\\,\\tan\\frac{\\beta}{2}\\,\\lvert\\cos(\\varphi - a)\\rvert"></div>
      <p>Модельдеуде көрінген беттің ені орташа 4–15 см қатемен бағаланады. Тереңдігі робот кедергінің жанынан өткенде ғана көрінеді, ал биіктігі мен көлемін бір көлденең жазықтықта сканерлейтін датчик өлшей алмайды (ол үшін тігінен бұратын екінші серво керек).</p>` },
    { t: "9. Аппараттық бөлік", h: `
      <ul>
        <li><b>Контроллер:</b> ESP32 кеңейту платасында (MicroPython), Bluetooth LE және Wi-Fi.</li>
        <li><b>Жетек:</b> 4 × DC мотор (сары редукторлы, дөңгелек ⌀ 65 мм), L298N драйвері. Сол жақ жұбы — ENB 13 / IN3 32 / IN4 33, оң жақ жұбы — ENA 25 / IN1 26 / IN2 27, PWM 1 кГц.</li>
        <li><b>Радар:</b> алдыңғы SG90 (сигнал GPIO 23) және оған бекітілген VL53L0X (I2C, 0x29). Серво ортасы (90°) роботтың тура алдына қарайды, ауытқуын сайттағы «Серво ортасын түзету» реттейді.</li>
        <li><b>Гироскоп:</b> MPU-6050 (I2C, 0x68), VL53L0X-пен бір шинада (SDA 21, SCL 22). Роботтың бағыты θ осыдан есептеледі, робот тұрғанда нөлі автоматты түзетіледі.</li>
        <li><b>Қуат:</b> 2 × 18650 (7,4 В) батарея қорабы → L298N, ESP32 мен серво 5 В-тан.</li>
        <li><b>Артқы HC-SR04:</b> TRIG 18 / ECHO 19 (кернеу бөлгіш), артқа шегінгенде соқпау үшін.</li>
        <li><b>Энкодерлер:</b> 2 × LM393 (сол — GPIO 34, оң — GPIO 35, VCC 3.3V), 20 тесікті диск, бір импульс ≈ 1 см.</li>
        <li><b>Одометрия:</b> бағыт MPU-6050 гироскопынан, жүрілген жол LM393 энкодерлерінен (энкодер сигналы болмаса — PWM → жылдамдық моделінен).</li>
      </ul>
      <p>Сайт роботтың «миы» болады: робот телеметрия жібереді (10 Гц), сайт DWA немесе TEB арқылы (v, ω) есептейді, ал робот оны сол / оң жақ моторлардың PWM-іне айналдырады.</p>` },
  ];

  const ARCH = `<svg viewBox="0 0 1180 262" xmlns="http://www.w3.org/2000/svg" font-family="Segoe UI, sans-serif">
    <defs><marker id="ar" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto"><path d="M0 0 10 5 0 10z" fill="#8b97b3"/></marker></defs>
    <g font-size="13" fill="#e6ebf5">
      <rect x="10" y="30" width="170" height="70" rx="10" fill="#0e3a47" stroke="#0e7490"/><text x="95" y="60" text-anchor="middle" font-weight="700">Радар VL53L0X</text><text x="95" y="80" text-anchor="middle" font-size="11.5" fill="#9fd3e0">SG90, ±60°, 20 Гц</text>
      <rect x="10" y="150" width="170" height="70" rx="10" fill="#1d2b4d" stroke="#3c5694"/><text x="95" y="180" text-anchor="middle" font-weight="700">Одометрия</text><text x="95" y="200" text-anchor="middle" font-size="11.5" fill="#9db8ff">MPU-6050 + PWM</text>
      <rect x="230" y="70" width="150" height="110" rx="10" fill="#22283d" stroke="#475569"/><text x="305" y="112" text-anchor="middle" font-weight="700">ESP32</text><text x="305" y="132" text-anchor="middle" font-size="11.5" fill="#8b97b3">MicroPython</text><text x="305" y="152" text-anchor="middle" font-size="11.5" fill="#8b97b3">BLE / Wi-Fi</text>
      <rect x="430" y="20" width="560" height="210" rx="14" fill="none" stroke="#33436b" stroke-dasharray="6 5"/><text x="445" y="42" font-size="12" fill="#8b97b3">Сайт (GitHub Pages)</text>
      <rect x="450" y="60" width="150" height="60" rx="10" fill="#18223a" stroke="#33436b"/><text x="525" y="86" text-anchor="middle" font-weight="700">Қабылдау</text><text x="525" y="104" text-anchor="middle" font-size="11.5" fill="#8b97b3">нүктелер жады</text>
      <rect x="450" y="150" width="150" height="60" rx="10" fill="#18223a" stroke="#16a34a"/><text x="525" y="176" text-anchor="middle" font-weight="700">A* маршрут</text><text x="525" y="194" text-anchor="middle" font-size="11.5" fill="#86efac">белгілі карта</text>
      <rect x="640" y="60" width="150" height="60" rx="10" fill="#132a55" stroke="#4f8cff"/><text x="715" y="96" text-anchor="middle" font-weight="700">DWA</text>
      <rect x="640" y="150" width="150" height="60" rx="10" fill="#3d2410" stroke="#ff8a3d"/><text x="715" y="186" text-anchor="middle" font-weight="700">TEB</text>
      <rect x="830" y="105" width="140" height="60" rx="10" fill="#3b1520" stroke="#b91c1c"/><text x="900" y="131" text-anchor="middle" font-weight="700">Қауіпсіздік</text><text x="900" y="149" text-anchor="middle" font-size="11.5" fill="#fca5a5">collision monitor</text>
      <rect x="1010" y="70" width="160" height="110" rx="10" fill="#22283d" stroke="#475569"/><text x="1090" y="105" text-anchor="middle" font-weight="700">(v, ω) → PWM</text><text x="1090" y="127" text-anchor="middle" font-size="11.5" fill="#8b97b3">u_L, u_R</text><text x="1090" y="149" text-anchor="middle" font-size="11.5" fill="#8b97b3">L298N + 4 мотор</text>
    </g>
    <g stroke="#8b97b3" stroke-width="1.8" fill="none" marker-end="url(#ar)">
      <path d="M180 65 H205 V110 H228"/><path d="M180 185 H205 V140 H228"/><path d="M380 110 H448 V95"/>
      <path d="M525 120 V148"/><path d="M600 90 H638"/><path d="M600 180 H638"/><path d="M600 165 C620 140 620 110 638 100"/>
      <path d="M790 90 C810 90 810 125 828 128"/><path d="M790 180 C810 180 810 145 828 142"/><path d="M970 135 H1008"/>
      <path d="M1090 180 V236 H305 V182" stroke-dasharray="5 4"/>
    </g>
    <text x="700" y="254" font-size="11.5" fill="#8b97b3" text-anchor="middle">телеметрия 10 Гц ← робот · (v, ω) команда → робот</text>
  </svg>`;

  let done = false;
  function render() {
    if (!done) {
      document.getElementById("archSvg").innerHTML = ARCH;
      document.getElementById("theory").innerHTML = CARDS.map(c => `<div class="card tcard"><h3>${c.t}</h3>${c.h}</div>`).join("");
      done = true;
    }
    if (window.katex) {
      document.querySelectorAll("#theory .eq[data-tex]").forEach(el => {
        if (el.dataset.done) return;
        let tex = el.dataset.tex;
        if (tex.length > 70 && tex.includes("\\qquad")) tex = "\\begin{gathered}" + tex.split("\\qquad").join("\\\\[4pt]") + "\\end{gathered}";
        try { window.katex.render(tex, el, { displayMode: true, throwOnError: false }); el.dataset.done = 1; } catch (e) { el.textContent = el.dataset.tex; }
      });
    } else {
      document.querySelectorAll("#theory .eq[data-tex]").forEach(el => { if (!el.textContent) el.textContent = el.dataset.tex; });
      setTimeout(render, 400);
    }
  }
  window.Theory = { render };
})();
