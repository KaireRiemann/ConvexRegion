#!/usr/bin/env python3
"""Export a reproducible report and plots from benchmark CSV/seed traces."""
import csv
import json
from pathlib import Path
import statistics
import re
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ws=Path(__file__).resolve().parents[3]
source=ws/'results/kr_4byte_sub2'
strict_source=ws/'results/kr_1byte_sub2'
output=ws/'results/analysis';output.mkdir(exist_ok=True)
rows=list(csv.DictReader((source/'summary.csv').open()))
strict=list(csv.DictReader((strict_source/'summary.csv').open()))
scenes=['empty','forest','gates','mixed','ellipsoids','polyhedra','dense']
strategies=['uniform_uncovered','rejection','clearance_candidates']
labels=['Uniform remaining','Rejection','Clearance (16)']
colors=['#2878b5','#e58b27','#269c81']
lookup={(r['scene'],r['map_seed'],r['seed_strategy']):r for r in rows}
text=['# 完整环境提取：实测结果与分析\n',
'2026-12-07，`ros1_noetic`，Release C++17。环境来自 kr_param_map；20×20×5 m，0.2 m 分辨率，250000 体素。无 ROG、无传感器融合、clearance=0。覆盖验收使用 2³ 个子体素/原体素的严格体积下界。地图种子为 1、7，提取随机种子固定 42。每一行来自独立提取进程。\n',
f'4 字节基准：**{sum(r["targets_met"]=="True" for r in rows)}/{len(rows)} 达标**。1 字节基准：**{sum(r["targets_met"]=="True" for r in strict)}/{len(strict)} 达标**。两个完整 CSV 分别位于 `results/kr_4byte_sub2/summary.csv` 和 `results/kr_1byte_sub2/summary.csv`。\n',
'## 当前 demo 默认方法：16 候选净空优选\n',
'下表使用 map_seed=1。内存两列是同一几何表征除以不同栅格 payload；只有最后的 4 字节列是本次提取采用的预算。\n',
'| 地图 | 保守体积覆盖 | 完整原体素覆盖 | 区域数 | 平面数 | /uint8 栅格 | /float32 栅格 | 核心提取秒 |\n|---|---:|---:|---:|---:|---:|---:|---:|\n']
for scene in scenes:
    r=lookup[(scene,'1','clearance_candidates')]
    text.append(f'| {scene} | {100*float(r["coverage_lower_bound"]):.2f}% | {100*float(r["whole_voxel_union_coverage"]):.2f}% | {r["regions"]} | {r["planes"]} | {100*float(r["memory_ratio_uint8"]):.2f}% | {100*float(r["memory_ratio_float32"]):.2f}% | {float(r["extraction_seconds"]):.3f} |\n')
text+=['\n`whole_voxel_union_coverage` 要求该原体素的所有子体素都被认证；验收体积还计入部分原体素内已经认证的子体素。这是可证明的体积，不是用中心覆盖率充当体积。\n',
'## 选择器对照\n','下表同样使用 map_seed=1，全部达到同一 80% 下界目标。\n',
'| 地图 | 均匀残余：区域数/秒 | 普通拒绝：区域数/秒 | 候选优选：区域数/秒 |\n|---|---:|---:|---:|\n']
region_ratios=[];time_ratios=[]
for scene in scenes:
    values=[]
    for strategy in strategies:
        r=lookup[(scene,'1',strategy)];values.append(f'{r["regions"]} / {float(r["extraction_seconds"]):.3f}')
    text.append('| '+scene+' | '+' | '.join(values)+' |\n')
    if scene!='empty':
        for seed in ['1','7']:
            uniform=lookup[(scene,seed,'uniform_uncovered')];clearance=lookup[(scene,seed,'clearance_candidates')]
            region_ratios.append(1-int(clearance['regions'])/int(uniform['regions']))
            time_ratios.append(1-float(clearance['extraction_seconds'])/float(uniform['extraction_seconds']))
text.append(f'\n在这 12 张非空地图上，候选优选相对均匀残余采样的区域数降幅中位数为 **{100*statistics.median(region_ratios):.1f}%**，核心耗时降幅中位数为 **{100*statistics.median(time_ratios):.1f}%**。这是当前固定提取 seed 的配对实测，不是统计显著性结论，也不保证任意环境都更好。\n')
text+=['\n![区域数量比较](../results/analysis/regions.png)\n',
'普通拒绝与均匀合格集合采样的接收分布相同。拒绝方法多消耗随机数，两者同 seed 的单次输出不要求相同；不能将这种差异误解为前者区域质量必然较差。候选优选多花费 K 次净空查询，但本次较少的 FIRI/覆盖更新通常抵消了这部分成本。\n',
'## 混合场景的覆盖增长\n','每条曲线读取同一地图、不同选择器的种子 trace。横轴为实际 FIRI 调用次数；纵轴是已去重的子体素体积下界。\n',
'![覆盖与内存增长](../results/analysis/convergence.png)\n',
'## 严格 1 字节预算的失败结果\n','下列失败结果没有隐藏，也没有标为成功。\n',
'| 场景 | 地图 seed | 选择器 | 停止时覆盖下界 | /uint8 内存 | 状态 |\n|---|---:|---|---:|---:|---|\n']
for r in strict:
    if r['targets_met']!='True':text.append(f'| {r["scene"]} | {r["map_seed"]} | {r["seed_strategy"]} | {100*float(r["coverage_lower_bound"]):.2f}% | {100*float(r["memory_ratio"]):.2f}% | {r["status"]} |\n')
text+=['\n因此，目前可以支持“相对 float32 概率栅格压缩到 50% 内”的实验结论；不能宣称相对已经压成 1 字节的静态占据栅格也总能达标。当前输出仍是 double 半空间，未通过降低系数精度掩盖内存开销。\n',
'## 评价口径与版本变化\n',
'原整格版本的结果保留在 `results/kr_4byte/summary.csv`、`results/kr_1byte/summary.csv`；未压缩平面/未改进中心选择的早期对照在 `results/kr/before_pruning.csv`。这些阶段参数不同，不应直接合并成一个统计样本。\n',
'引入子体素下界的原因是整格指标在曲面/门框边界明显低估已覆盖体积。对相同输出几何，细分只是增加可认证体积，不改变障碍或放宽碰撞规则。提取时使用更紧的下界会更早达到目标，因此最终区域集合可能更小。所有 metrics 记录 `coverage_subdivisions`，保留粗粒度覆盖比例与体素中心覆盖比例供核查。\n',
'## 验证范围\n',
'- 核心自测：空场、全阻挡、无效输入、三个选择器、seed 不重复、探索 seed 不在旧并集内、相同输入重复提取的半空间复现、预算/区域数/尝试次数/原始抽样次数限制；另对 1/2/4 子划分独立枚举各子体素并集计数。\n',
'- 每个发布的结果都执行全区域×全障碍体素分离审计；预算失败也输出实际状态。所有 static 记录 `rog_probability_buffer_bytes=0`。\n',
'- 不同选择器使用同一地图消息，并记录 SHA256；混合场景重新生成得到逐字节一致的 occupancy。\n',
'- `smoke_kr.py` 实际启动 RViz，验证黄色 seed marker、混合场景，以及运行中切换到 forest 后旧结果失效、新地图完整提取。截图在 `results/kr_rviz/`。\n',
'- 提取耗时不包含地图生成、最终额外审计、JSON 写入和 RViz 顶点/网格生成；RSS 为提取节点峰值，几何内存不是整个 ROS 系统内存。\n',
'- 这些地图测试不证明真机适用性、连续解析曲面精确性或规划连通性。80% 体积覆盖仍可能漏掉低体积的重要窄通道。当前 80% 测试未进入边界补全阶段，相关计数保留在 metrics/trace 中。\n']
smoke_path=ws/'results/kr_rviz/smoke_metrics.json'
if smoke_path.exists():
    inflated=[m for m in json.loads(smoke_path.read_text()) if m.get('clearance',0)>0]
    if inflated:
        r=inflated[-1]
        text.append(f'\n## 静态膨胀补充测试\n\nforest、map_seed=7、clearance=0.2 m，已验证无需 ROG 的直接障碍膨胀：保守覆盖 {100*r["coverage_lower_bound"]:.2f}%，{r["regions"]} 个凸区域，几何内存相对 float32 栅格 {100*r["memory_ratio_float32"]:.3f}%。此补充测试不包含在前述 42 组无额外膨胀的统计中。\n')
report=''.join(text)
report=re.sub(r'(?m)^(#{1,6} .+)\n(?!\n)', r'\1\n\n', report)
report=re.sub(r'(?m)([^\n])\n(#{1,6} )', r'\1\n\n\2', report)
(ws/'docs/RESULTS.md').write_text(report)
fig,ax=plt.subplots(figsize=(11,4.5),layout='constrained')
for j,(strategy,label,color) in enumerate(zip(strategies,labels,colors)):
    heights=[int(lookup[(s,'1',strategy)]['regions']) for s in scenes]
    ax.bar([i+(j-1)*.25 for i in range(len(scenes))],heights,width=.24,label=label,color=color)
ax.set_xticks(range(len(scenes)),scenes);ax.set_ylabel('Convex regions at >=80% certified volume')
ax.set_title('kr_param_map | 20 x 20 x 5 m | 0.2 m | map seed 1 | extraction seed 42')
ax.legend(frameon=False);ax.grid(axis='y',alpha=.18);ax.set_axisbelow(True)
fig.savefig(output/'regions.png',dpi=160);plt.close(fig)
fig,axes=plt.subplots(1,2,figsize=(11,4),layout='constrained')
for strategy,label,color in zip(strategies,labels,colors):
    traces=list(csv.DictReader((source/f'mixed_map1_{strategy}_seeds.csv').open()))
    traces=[t for t in traces if t['decision']=='accepted']
    x=[0]+[int(t['attempt']) for t in traces]
    axes[0].plot(x,[0]+[100*float(t['coverage']) for t in traces],label=label,color=color)
    axes[1].plot(x,[0]+[100*int(t['geometry_bytes'])/1000000 for t in traces],label=label,color=color)
axes[0].axhline(80,ls='--',lw=1,color='black',alpha=.5);axes[0].set_ylabel('Certified free-space volume (%)');axes[0].set_ylim(0,85)
axes[1].set_ylabel('Geometry / float32 grid payload (%)')
for ax in axes:ax.set_xlabel('FIRI calls');ax.grid(alpha=.2)
axes[0].legend(frameon=False);fig.suptitle('Mixed environment: incremental union coverage and retained geometry')
fig.savefig(output/'convergence.png',dpi=160);plt.close(fig)
print('Report and plots written to',ws/'docs/RESULTS.md',output)
