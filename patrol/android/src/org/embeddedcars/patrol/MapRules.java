package org.embeddedcars.patrol;

import java.util.EnumMap;

/** Patrol map tuning. Distances are stored in mm; evidence is the grid's signed integer score. */
final class MapRules {
    enum Option {
        CELL("格子边长", 10, 5, 20, "cm"),
        BLOCK("黑格判定分数", 2, 1, 9, "分"),
        FREE("白格判定分数（空闲证据）", 1, 1, 8, "分"),
        BLOCK_CAP("障碍累计分上限", 9, 1, 16, "分"),
        FREE_CAP("空闲累计分上限", 8, 1, 16, "分"),
        SINGLE("原地复核距离", 250, 0, 1500, "mm"),
        BASELINE("不同车位最小间隔", 120, 10, 1000, "mm"),
        COUNT("连续有效回波", 3, 1, 10, "次"),
        SPREAD("稳定回波允许距离差", 50, 0, 200, "mm"),
        EDGE("格线防抖余量", 0, 0, 25, "mm"),
        NEAR("近距上限", 1000, 50, 3999, "mm"),
        MID("中距上限", 1545, 51, 4000, "mm"),
        HIT_NEAR("近距命中", 3, 1, 9, "分"),
        HIT_MID("中距命中", 2, 1, 9, "分"),
        HIT_FAR("远距命中", 1, 1, 9, "分"),
        PASS_NEAR("近距穿过", 2, 1, 8, "分"),
        PASS_MID("中距穿过", 1, 1, 8, "分"),
        PASS_FAR("远距穿过", 1, 1, 8, "分"),
        BODY("车身经过的辅助空闲分", 1, 1, 8, "分"),
        DETOUR("绕行时确认障碍", 5, 1, 9, "分");

        final String label, unit;
        final int initial, min, max;
        Option(String label,int initial,int min,int max,String unit) {
            this.label=label; this.initial=initial; this.min=min; this.max=max; this.unit=unit;
        }
    }

    static final MapRules DEFAULT = new MapRules(new EnumMap<>(Option.class));
    private final EnumMap<Option,Integer> values = new EnumMap<>(Option.class);

    MapRules(EnumMap<Option,Integer> requested) {
        for (Option option : Option.values()) {
            Integer entry=requested.get(option);
            int value=entry==null ? option.initial : entry;
            if (value<option.min || value>option.max)
                throw new IllegalArgumentException(option.label+"应在 "+option.min+"–"+option.max+" "+option.unit+" 之间");
            values.put(option,value);
        }
        if (get(Option.BLOCK)>get(Option.BLOCK_CAP) || get(Option.FREE)>get(Option.FREE_CAP))
            throw new IllegalArgumentException("判定分数不能高于对应的累计分上限");
        int cell=get(Option.CELL);
        if (cell!=5 && cell!=10 && cell!=20) throw new IllegalArgumentException("格子边长可选 5、10 或 20 cm");
        if (get(Option.NEAR)>=get(Option.MID)) throw new IllegalArgumentException("近距上限须小于中距上限");
        if (get(Option.SINGLE)>get(Option.MID)) throw new IllegalArgumentException("原地复核距离须在中距上限以内");
        if (get(Option.HIT_NEAR)<get(Option.HIT_MID) || get(Option.HIT_MID)<get(Option.HIT_FAR) ||
            get(Option.PASS_NEAR)<get(Option.PASS_MID) || get(Option.PASS_MID)<get(Option.PASS_FAR))
            throw new IllegalArgumentException("近距权重应大于或等于中距，中距应大于或等于远距");
    }

    MapRules withCellCm(int cm) {
        EnumMap<Option,Integer> next=new EnumMap<>(values);
        next.put(Option.CELL,cm);
        return new MapRules(next);
    }

    int get(Option o) { return values.get(o); }
    String valuesForLog() { return values.toString(); }
    int cellMm() { return 10*get(Option.CELL); }
    int hitWeight(int mm) {
        return get(mm<=get(Option.NEAR) ? Option.HIT_NEAR : mm<=get(Option.MID) ? Option.HIT_MID : Option.HIT_FAR);
    }
    int passWeight(int mm) {
        return get(mm<=get(Option.NEAR) ? Option.PASS_NEAR : mm<=get(Option.MID) ? Option.PASS_MID : Option.PASS_FAR);
    }
}
