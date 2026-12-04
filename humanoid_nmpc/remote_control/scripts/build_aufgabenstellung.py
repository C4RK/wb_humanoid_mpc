"""Build the revised Aufgabenstellung (task description) from the original docx.

Outputs, next to the original in ~/Downloads:
  *_修订对比.docx  tracked changes against the original
  *_最终版.docx    all changes accepted (English)
  *_中文版.docx    Chinese translation of the final version

Usage: python3 build_aufgabenstellung.py <workdir> <docx-skill-dir> <venv-python>
"""
import html, os, re, shutil, subprocess, sys, zipfile

WORK, SKILL, VPY = sys.argv[1:4]
SRC = os.path.expanduser("~/Downloads/Aufgabenstellung_Kun_Wang.docx")
OUT_T = os.path.expanduser("~/Downloads/Aufgabenstellung_Kun_Wang_修订对比.docx")
OUT_F = os.path.expanduser("~/Downloads/Aufgabenstellung_Kun_Wang_最终版.docx")
OUT_Z = os.path.expanduser("~/Downloads/Aufgabenstellung_Kun_Wang_中文版.docx")
AUTH, DATE = "Kun Wang", "2026-12-01T00:00:00Z"

EN = {
37: "Humanoid robots like the Unitree G1 have a human-like upper body, yet real-time arm teleoperation remains difficult [1, 2]. Wearable sensors do not sit at the same place on the arm each time they are put on, and the human arm and the robot arm differ in joint ranges and geometry, so a target that is valid for the human may exceed the robot's joint limits or drive the arm into its own torso. Electromagnetic (EM) tracking offers an alternative to optical and IMU-based systems: it provides drift-free 6-DOF poses without line-of-sight limitations [3].",
38: "This thesis presents a human-to-robot arm motion retargeting system for the left arm of the Unitree G1. The operator wears one EM transmitter on the chest and two receivers on the upper arm and the forearm. A short calibration with a few reference poses estimates how the receivers are mounted each time they are put on. The five arm joints (shoulder pitch, roll and yaw, elbow and forearm rotation) are then estimated in real time and mapped to the robot, and a safety layer keeps the commands within the joint limits, rate limits and torso clearance before they are executed on the real robot.",
40: "Core Problem: Sensor mounting uncertainty and safe execution on the robot.",
41: "To control a humanoid robot arm in real time, the motion of the human arm has to be measured and mapped to the robot joints.",
42: "A wearable sensor measures its own pose, not the pose of the arm segment [4]. Each time the receivers are put on, their position and orientation on the arm change, so fixed offsets from an earlier session no longer apply. With only two receivers, some joints are hard to observe, for example the shoulder yaw when the arm is straight. In addition, a command copied directly from the human can exceed the robot's joint limits or move its arm into the torso. EM tracking measures accurate poses without line-of-sight blocks, but a fast calibration each time the receivers are put on and a safe execution chain on the real robot are still needed.",
54: "Current systems typically use optical motion capture, cameras or IMU-based suits to capture human arm motion and map it to humanoid robots [1, 6]. Optical systems need a line of sight and a dedicated room, camera-based methods suffer from depth ambiguity and observe forearm rotation poorly [7], and IMUs drift and are disturbed by magnetic fields.",
55: "EM tracking is a highly mature technology widely used in medical fields, such as surgical navigation and endoscope guidance [3]. It directly outputs accurate, absolute 6-DOF poses in real time, and it works even when the sensors are hidden from view. While EM sensors are highly reliable, they have rarely been used for real-time arm teleoperation of humanoid robots.",
56: "Calibration methods for wearable sensors are either static, requiring one exact pose [8], or functional, requiring repeated single-axis motions [9]. A fast calibration with a few reference poses, which can be repeated each time the sensors are put on and checked by its residuals, is still missing for EM-based arm teleoperation.",
63: "The goal of this thesis is to build and test an arm motion retargeting system for the humanoid robot using an EM tracker.",
65: "Set up the EM tracking hardware in the lab, including 3D-printed non-metallic mounts for the transmitter on the chest and the receivers on the upper arm and the forearm. Write a ROS2 driver node that reads the 6-DOF poses of both receivers and publishes synchronized pose pairs.",
66: "Design and implement a mounting calibration. Each time the receivers are put on, the algorithm uses a few reference poses to estimate the relation between the receivers and the arm segments and checks the result by its residuals and repeatability.",
67: "Estimate the five DOF of the left arm (shoulder pitch, roll and yaw, elbow and forearm rotation) in real time, including the handling of poses in which a joint cannot be observed.",
68: "Write a retargeting node that maps the five estimated joints to the G1 left arm in joint space, together with a safety layer of joint limits, rate limits and torso collision protection. Connect it to the real robot through the Unitree Arm SDK with gradual take-over and release, while the official controller keeps the robot standing.",
69: "Validate the pipeline first in MuJoCo simulation, then on the real Unitree G1. Evaluate the repeatability of the calibration, compare the EM estimate with an independent two-camera visual reference, and measure the joint tracking error of the real robot.",
71: "After a short calibration, the operator can control the robot arm directly without manual parameter tuning, also after putting the sensors on again. By using the absolute poses of the EM tracker, the estimate does not drift during long sessions and keeps working when the sensors are out of sight. The safety layer keeps every command within the joint limits and away from the torso, and the gradual take-over and release avoid jumps when control is handed over. The operator only wears a small transmitter and two receivers, so no motion capture room or full-body suit is needed.",
75: "Analysis of the Unitree G1 23 DoF left arm: joint order, zero positions, joint limits and collision geometry.",
77: "Development of the mounting calibration, the five-DOF arm estimation, the joint-space retargeting and the safety layer.",
83: "Currently, the system is purely visual; the user cannot feel what the robot touches. By adding a force sensor to the robot’s wrist and using a haptic controller on the operator, the user could feel physical resistance, enabling delicate tasks like medical palpation or industrial assembly.",
84: "In this work, only the left arm is controlled, and the robot stands with its official controller. The system can be extended to both arms and to further wrist joints.",
}
# caption number runs: (paragraph, old run text, new run text)
FIGDIR = os.path.join(WORK, "..", "figs")
FIG_PICERNO = os.path.expanduser("~/humanoid_mpc_ws/src/wb_humanoid_mpc/humanoid_nmpc/remote_control/docs/figures/ch2_sensing_imu.jpg")
FIG_PENCO = os.path.join(FIGDIR, "task_fig_penco.jpg")   # optional, added when available
FIG_H2O = os.path.join(FIGDIR, "task_fig_h2o.jpg")
HAVE_PENCO = os.path.exists(FIG_PENCO)
N_H2O = 4 if HAVE_PENCO else 3
CAP_EN = {52: "Fig. 1: Human-robot arm configuration mapping [5].",
          61: f"Fig. {N_H2O}: Real-time humanoid teleoperation with an RGB camera [6]."}
CAP_ZH = {52: "图 1：人与机器人手臂构型映射 [5]。",
          61: f"图 {N_H2O}：基于 RGB 相机的人形机器人实时遥操作 [6]。"}
NEWFIG_EN = {"picerno": "Fig. 2: Inertial sensor placement on the upper limb [4].",
             "penco": "Fig. 3: Human-to-humanoid motion retargeting with a wearable suit [1]."}
NEWFIG_ZH = {"picerno": "图 2：上肢惯性传感器的佩戴位置 [4]。",
             "penco": "图 3：基于可穿戴动捕服的人到人形机器人动作重定向 [1]。"}
REF_BAI, REF_JIANG = 91, 92
FIG1_ANCHOR, FIG1_CAPTION, FIG2_BOX, FIG2_CAPTION = 43, 52, 57, 61
REFS_BEFORE_BAI = [
 "Penco L, Clément B, Modugno V, et al. Robust real-time whole-body motion retargeting from human to humanoid[C]//2018 IEEE-RAS 18th International Conference on Humanoid Robots. IEEE, 2018: 425-432.",
 "Darvish K, Tirupachuri Y, Romualdi G, et al. Whole-body geometric retargeting for humanoid robots[C]//2019 IEEE-RAS 19th International Conference on Humanoid Robots. IEEE, 2019: 679-686.",
 "Franz A M, Haidegger T, Birkfellner W, et al. Electromagnetic tracking in medicine: a review of technology, validation, and applications[J]. IEEE Transactions on Medical Imaging, 2014, 33(8): 1702-1725.",
 "Picerno P, Caliandro P, Iacovelli C, et al. Upper limb joint kinematics using wearable magnetic and inertial measurement units: an anatomical calibration procedure based on bony landmark identification[J]. Scientific Reports, 2019, 9: 14449.",
]
REFS_AFTER_BAI = [
 "He T, Luo Z, Xiao W, et al. Learning human-to-humanoid real-time whole-body teleoperation[C]//2024 IEEE/RSJ International Conference on Intelligent Robots and Systems. IEEE, 2024: 8944-8951.",
 "Cao Z, Simon T, Wei S E, et al. Realtime multi-person 2D pose estimation using part affinity fields[C]//Proceedings of the IEEE Conference on Computer Vision and Pattern Recognition. 2017: 7291-7299.",
 "Zabat M, Ababou A, Ababou N, et al. IMU-based sensor-to-segment multiple calibration for upper limb joint angle measurement: a proof of concept[J]. Medical & Biological Engineering & Computing, 2019, 57(11): 2449-2460.",
 "Seel T, Raisch J, Schauer T. IMU-based joint angle measurement for gait analysis[J]. Sensors, 2014, 14(4): 6891-6909.",
]

ZH = {
1: "学生论文任务书",
2: "“基于电磁跟踪的人形机器人遥操作自适应人体到机器人手臂动作重定向”",
7: "本论文在慕尼黑工业大学微技术与医疗器械技术教席完成。",
9: "学生：", 13: "学号：", 17: "论文类型：", 18: "硕士论文", 21: "导师（MiMed）：",
36: "引言",
37: "Unitree G1 等人形机器人具有与人相似的上半身结构，但手臂的实时遥操作仍然困难 [1, 2]。可穿戴传感器每次佩戴后在手臂上的位置都不完全相同；人与机器人手臂的关节范围和几何形状也不同，对人有效的目标可能超出机器人的关节限位，或使机器人手臂撞向自身躯干。与光学和 IMU（Inertial Measurement Unit）方案相比，EM（Electromagnetic）跟踪不需要视线，并能给出无漂移的六自由度位姿 [3]。",
38: "本论文为 Unitree G1 的左臂设计一套人体到机器人的手臂动作重定向系统。操作者在胸前佩戴一个 EM 发射器，在大臂和前臂各佩戴一个接收器。每次佩戴后，用几个参考姿势做一次简短标定，估计接收器的安装关系；随后实时估计手臂的五个自由度（肩部 pitch、roll、yaw，肘部屈伸和前臂旋转）并映射到机器人。命令在真机上执行之前，先经过安全层，保证关节限位、速度限制和与躯干的间隙。",
39: "问题描述",
40: "核心问题：传感器安装的不确定性与真机上的安全执行。",
41: "要实时控制人形机器人的手臂，需要测量人体手臂的运动并映射到机器人关节。",
42: "可穿戴传感器测得的是传感器自身的位姿，而不是手臂肢段的位姿 [4]。每次重新佩戴后，接收器在手臂上的位置和朝向都会改变，之前得到的固定偏置不再适用。只用两个接收器时，部分关节难以观测，例如直臂时的肩部 yaw。此外，直接照搬人体动作的命令可能超出机器人的关节限位，或使手臂撞向躯干。EM 跟踪可以在有遮挡时准确测量位姿，但仍需要一种每次佩戴后都能快速完成的标定方法，以及一条在真机上安全执行的命令链路。",
52: "图 1：人与机器人手臂构型映射 [5]。",
53: "研究现状",
54: "现有系统通常用光学动作捕捉、相机或 IMU 动捕服采集人体手臂动作，再映射到人形机器人 [1, 6]。光学系统需要视线和专用场地；基于相机的方法存在深度歧义，难以观测前臂旋转 [7]；IMU 会漂移，并受磁场干扰。",
55: "EM 跟踪是一项成熟技术，广泛用于手术导航、内窥镜引导等医疗领域 [3]。它能实时直接输出准确的绝对六自由度位姿，在传感器被遮挡时也能工作。尽管 EM 传感器可靠性很高，但很少用于人形机器人手臂的实时遥操作。",
56: "可穿戴传感器的标定方法分为两类：静态方法要求保持一个准确的姿势 [8]，功能性方法要求重复做单轴运动 [9]。对于基于 EM 的手臂遥操作，目前还缺少一种只需几个参考姿势、每次佩戴后都能重做、并能用残差检查结果的快速标定方法。",
61: "图 2：基于相机的手臂动作映射 [10]。",
62: "任务描述",
63: "本论文的目标是用 EM 跟踪器为人形机器人搭建并测试一套手臂动作重定向系统。",
64: "任务：",
65: "在实验室搭建 EM 跟踪硬件，包括胸前发射器以及大臂、前臂接收器的 3D 打印非金属固定件。编写 ROS 2 驱动节点，读取两个接收器的六自由度位姿，并发布同步的位姿对。",
66: "设计并实现安装标定。每次佩戴后用几个参考姿势估计接收器与手臂肢段之间的关系，并用残差和重复性检查标定结果。",
67: "实时估计左臂的五个自由度（肩部 pitch、roll、yaw，肘部屈伸和前臂旋转），并处理某个关节无法观测的姿态。",
68: "编写重定向节点，在关节空间把五个估计量映射到 G1 左臂，并加入由关节限位、速度限制和躯干碰撞保护组成的安全层。通过 Unitree Arm SDK 连接真机，采用渐进接管和渐进释放，机器人的站立由官方控制器负责。",
69: "先在 MuJoCo 仿真中验证整个流程，再在 Unitree G1 真机上验证。评价标定的重复性，将 EM 估计与独立的双相机视觉参考进行对比，并测量真机的关节跟踪误差。",
70: "预期效果与系统特点",
71: "经过简短标定后，操作者无需手动调参即可直接控制机器人手臂，重新佩戴后同样适用。由于采用 EM 跟踪器的绝对位姿，长时间使用时估计结果不会漂移，传感器被挡住时也能正常工作。安全层使每条命令都在关节限位之内并远离躯干，渐进接管和渐进释放避免了控制权交接时的突跳。操作者只需佩戴一个小型发射器和两个接收器，不需要动捕场地或全身动捕服。",
72: "实施", 73: "步骤：",
74: "文献调研（EM 跟踪、人体到机器人的动作重定向、人形机器人手臂遥操作）。",
75: "分析 Unitree G1 23 自由度构型的左臂：关节顺序、零位、关节限位和碰撞几何。",
76: "调试 EM 跟踪硬件，开发实时发布六自由度位姿的 ROS 2 驱动节点。",
77: "开发安装标定、五自由度手臂估计、关节空间重定向和安全层。",
78: "仿真验证（MuJoCo）。",
79: "迁移到真机并进行实验验证。",
80: "结果的统计分析与论文撰写。",
81: "在教席研讨会上做最终报告。",
82: "后续工作展望",
83: "目前系统只能靠视觉反馈，操作者感受不到机器人接触到了什么。如果在机器人腕部加装力传感器，并在操作者一侧使用触觉控制器，操作者就能感受到物理阻力，从而完成医学触诊或工业装配等精细任务。",
84: "本论文只控制左臂，机器人的站立由官方控制器负责。系统可以扩展到双臂和更多腕部关节。",
85: "发表计划",
87: "本论文计划投稿至 IEEE 会议。",
88: "参考文献",
}

def paras(x):
    return [(m.start(), m.end()) for m in re.finditer(r'<w:p[ >].*?</w:p>', x, re.S)]

def unpack(src, d):
    shutil.rmtree(d, ignore_errors=True)
    zipfile.ZipFile(src).extractall(d)
    subprocess.run([VPY, os.path.join(SKILL, "scripts/merge_runs.py"), d + "/"], check=True, stdout=subprocess.DEVNULL)

def pack(d, out):
    if os.path.exists(out): os.remove(out)
    subprocess.run(["zip", "-qXrDy", out, "."], cwd=d, check=True)

nid = [9000]
def nextid():
    nid[0] += 1; return nid[0]
def T(s): return html.escape(s, quote=False)
def delrun(r): return re.sub(r'<w:t(\s[^>]*)?>', r'<w:delText\1>', r).replace('</w:t>', '</w:delText>')

def img_para(rid, docpr, cx, cy, tmpl_ppr):
    ppr = re.sub(r'<w:jc w:val="[^"]*"/>', '', tmpl_ppr).replace('</w:pPr>', '<w:jc w:val="center"/></w:pPr>') if '<w:jc' not in tmpl_ppr else tmpl_ppr
    return ('<w:p>' + ppr + '<w:r><w:drawing><wp:inline distT="0" distB="0" distL="0" distR="0">'
            f'<wp:extent cx="{cx}" cy="{cy}"/><wp:effectExtent l="0" t="0" r="0" b="0"/>'
            f'<wp:docPr id="{docpr}" name="Picture {docpr}"/><wp:cNvGraphicFramePr><a:graphicFrameLocks xmlns:a="http://schemas.openxmlformats.org/drawingml/2006/main" noChangeAspect="1"/></wp:cNvGraphicFramePr>'
            '<a:graphic xmlns:a="http://schemas.openxmlformats.org/drawingml/2006/main"><a:graphicData uri="http://schemas.openxmlformats.org/drawingml/2006/picture">'
            '<pic:pic xmlns:pic="http://schemas.openxmlformats.org/drawingml/2006/picture">'
            f'<pic:nvPicPr><pic:cNvPr id="{docpr}" name="Picture {docpr}"/><pic:cNvPicPr/></pic:nvPicPr>'
            f'<pic:blipFill><a:blip r:embed="{rid}"/><a:stretch><a:fillRect/></a:stretch></pic:blipFill>'
            f'<pic:spPr><a:xfrm><a:off x="0" y="0"/><a:ext cx="{cx}" cy="{cy}"/></a:xfrm><a:prstGeom prst="rect"><a:avLst/></a:prstGeom></pic:spPr>'
            '</pic:pic></a:graphicData></a:graphic></wp:inline></w:drawing></w:r></w:p>')

def build(lang, d):
    """Apply all edits as tracked changes to the original; lang = 'en' or 'zh'."""
    unpack(SRC, d)
    f = os.path.join(d, "word/document.xml"); x = open(f, encoding="utf8").read()
    from PIL import Image
    texts = dict(EN) if lang == "en" else dict(ZH)
    caps = CAP_EN if lang == "en" else CAP_ZH
    newcap = NEWFIG_EN if lang == "en" else NEWFIG_ZH
    texts.update(caps)
    sp = paras(x); new = {}
    def font(r): return fix_font(r) if lang == "zh" else r
    def ins_mark(ppr):
        mark = f'<w:ins w:id="{nextid()}" w:author="{AUTH}" w:date="{DATE}"/>'
        if '<w:rPr>' in ppr: return ppr.replace('<w:rPr>', '<w:rPr>' + mark, 1)
        return ppr.replace('</w:pPr>', '<w:rPr>' + mark + '</w:rPr></w:pPr>')
    def ins_para(ppr, rpr, txt, lead=""):
        return (f'<w:p>{ins_mark(ppr)}<w:ins w:id="{nextid()}" w:author="{AUTH}" w:date="{DATE}"><w:r>{font(rpr)}'
                f'<w:t xml:space="preserve">{lead}{T(txt)}</w:t></w:r></w:ins></w:p>')
    for i, txt in texts.items():
        p = x[sp[i][0]:sp[i][1]]
        m = re.match(r'(<w:p[^>]*>)(\s*<w:pPr>.*?</w:pPr>)?(.*)</w:p>$', p, re.S)
        body = m.group(3)
        runs = [r for r in re.findall(r'<w:r[ >].*?</w:r>', body, re.S) if '<w:t' in r and 'drawing' not in r]
        rpr = re.search(r'<w:rPr>.*?</w:rPr>', runs[0], re.S).group(0)
        for r in runs:
            body = body.replace(r, f'<w:del w:id="{nextid()}" w:author="{AUTH}" w:date="{DATE}">' + delrun(r) + '</w:del>', 1)
        body = body + f'<w:ins w:id="{nextid()}" w:author="{AUTH}" w:date="{DATE}"><w:r>{font(rpr)}<w:t xml:space="preserve">{T(txt)}</w:t></w:r></w:ins>'
        new[i] = m.group(1) + (m.group(2) or "") + body + '</w:p>'
    # media and relationships
    rels_f = os.path.join(d, "word/_rels/document.xml.rels"); rels = open(rels_f, encoding="utf8").read()
    ct_f = os.path.join(d, "[Content_Types].xml"); ct = open(ct_f, encoding="utf8").read()
    if 'Extension="jpg"' not in ct:
        ct = ct.replace('<Default ', '<Default Extension="jpg" ContentType="image/jpeg"/><Default ', 1)
    def add_media(src, name, rid):
        shutil.copy(src, os.path.join(d, "word/media", name))
        return rels.replace('</Relationships>', f'<Relationship Id="{rid}" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/image" Target="media/{name}"/></Relationships>')
    cap_p = x[sp[FIG1_CAPTION][0]:sp[FIG1_CAPTION][1]]
    cap_ppr = re.search(r'<w:pPr>.*?</w:pPr>', cap_p, re.S).group(0)
    cap_rpr = re.search(r'<w:r>(<w:rPr>.*?</w:rPr>)', cap_p, re.S).group(1)
    COLW = 2728595
    def fig_block(src, name, rid, docpr, txt, max_h):
        nonlocal rels
        w, h = Image.open(src).size
        cy = min(max_h, int(COLW * h / w)); cx = int(cy * w / h)
        rels = add_media(src, name, rid)
        ip = img_para(rid, docpr, cx, cy, cap_ppr)
        ip = ip.replace('<w:p>' + cap_ppr, '<w:p>' + ins_mark(cap_ppr), 1)
        ip = ip.replace('<w:r><w:drawing>', f'<w:ins w:id="{nextid()}" w:author="{AUTH}" w:date="{DATE}"><w:r><w:drawing>', 1).replace('</w:drawing></w:r></w:p>', '</w:drawing></w:r></w:ins></w:p>')
        return ip + ins_para(cap_ppr, cap_rpr, txt)
    # Fig. 2 (Picerno) after Fig. 1 caption
    new[FIG1_CAPTION] = new[FIG1_CAPTION] + fig_block(FIG_PICERNO, "task_picerno.jpg", "rId901", 901, newcap["picerno"], 1980000)
    # Fig. 3 (Penco) before the old Fig. 2 box
    box = x[sp[FIG2_BOX][0]:sp[FIG2_BOX][1]]
    rid = re.search(r'r:embed="([^"]+)"', box).group(1)   # image of the old Fig. 2
    penco = fig_block(FIG_PENCO, "task_penco.jpg", "rId902", 902, newcap["penco"], 1800000) if HAVE_PENCO else ""
    # old Fig. 2 image -> H2O, same width, new height
    target = re.search(r'Id="' + rid + r'"[^>]*Target="([^"]+)"', rels).group(1)
    w, h = Image.open(FIG_H2O).size
    Image.open(FIG_H2O).convert("RGB").save(os.path.join(d, "word", target), "PNG")
    old_cx, old_cy = 2728595, 641350; new_cy = int(old_cx * h / w)
    box = box.replace(f'cx="{old_cx}" cy="{old_cy}"', f'cx="{old_cx}" cy="{new_cy}"')
    box = box.replace('cx="2876550" cy="793115"', f'cx="2876550" cy="{793115 - old_cy + new_cy}"')
    new[FIG2_BOX] = penco + box
    # references: 4 new before Bai, 4 after Bai, Jiang deleted
    bai = x[sp[REF_BAI][0]:sp[REF_BAI][1]]; jiang = x[sp[REF_JIANG][0]:sp[REF_JIANG][1]]
    bppr = re.search(r'<w:pPr>.*?</w:pPr>', bai, re.S).group(0)
    brpr = re.search(r'<w:r>(<w:rPr>.*?</w:rPr>)', bai, re.S).group(1)
    new[REF_BAI] = "".join(ins_para(bppr, brpr, t, " ") for t in REFS_BEFORE_BAI) + bai + "".join(ins_para(bppr, brpr, t, " ") for t in REFS_AFTER_BAI)
    jm = re.match(r'(<w:p[^>]*>)(<w:pPr>.*?</w:pPr>)(.*)</w:p>$', jiang, re.S)
    jppr = jm.group(2).replace('<w:rPr>', f'<w:rPr><w:del w:id="{nextid()}" w:author="{AUTH}" w:date="{DATE}"/>', 1)
    jbody = re.sub(r'<w:r[ >].*?</w:r>', lambda mm: f'<w:del w:id="{nextid()}" w:author="{AUTH}" w:date="{DATE}">' + delrun(mm.group(0)) + '</w:del>', jm.group(3), flags=re.S)
    new[REF_JIANG] = jm.group(1) + jppr + jbody + '</w:p>'
    if lang == "zh":  # keep Fig. 1 in the right column after the shorter Chinese text
        anc = x[sp[FIG1_ANCHOR][0]:sp[FIG1_ANCHOR][1]]
        appr = re.search(r'<w:pPr>.*?</w:pPr>', anc, re.S).group(0)
        new[FIG1_ANCHOR] = '<w:p>' + appr + '<w:r><w:br w:type="column"/></w:r></w:p>' + new.get(FIG1_ANCHOR, anc)
    out = []; last = 0
    for i, (a, b) in enumerate(sp):
        if i in new: out += [x[last:a], new[i]]; last = b
    out.append(x[last:])
    open(f, "w", encoding="utf8").write("".join(out)); open(rels_f, "w", encoding="utf8").write(rels); open(ct_f, "w", encoding="utf8").write(ct)
    tp = os.path.join(WORK, f"tracked_{lang}.docx"); pack(d, tp); return tp

def fix_font(rpr):
    if '<w:rFonts' in rpr:
        if 'w:eastAsia=' in rpr: return re.sub(r'w:eastAsia="[^"]*"', 'w:eastAsia="SimSun"', rpr)
        return rpr.replace('<w:rFonts', '<w:rFonts w:eastAsia="SimSun"', 1)
    return rpr.replace('<w:rPr>', '<w:rPr><w:rFonts w:eastAsia="SimSun"/>', 1)

def accept(tp, fp):
    subprocess.run([VPY, os.path.join(SKILL, "scripts/accept_changes.py"), tp, fp], check=True, stdout=subprocess.DEVNULL)

tp = build("en", os.path.join(WORK, "t"))
fp = os.path.join(WORK, "final.docx"); accept(tp, fp)
tz = build("zh", os.path.join(WORK, "z"))
zp = os.path.join(WORK, "zh.docx"); accept(tz, zp)
for p in (tp, fp, zp):
    subprocess.run(["zip", "-d", p, "*/"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
shutil.copy(tp, OUT_T); shutil.copy(fp, OUT_F); shutil.copy(zp, OUT_Z)
print("built; Penco figure included:", HAVE_PENCO)
