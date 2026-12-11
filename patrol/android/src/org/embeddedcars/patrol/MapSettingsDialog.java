package org.embeddedcars.patrol;

import android.app.AlertDialog;
import android.content.SharedPreferences;
import android.graphics.Typeface;
import android.text.InputType;
import android.view.Gravity;
import android.view.View;
import android.view.WindowManager;
import android.widget.*;
import java.math.BigDecimal;
import java.util.EnumMap;
import org.embeddedcars.patrol.MapRules.Option;

final class MapSettingsDialog {
    private static final String PREFIX="patrol_map_";
    private static final int[] CELL_CM={5,10,20};
    private final MainActivity activity;
    private final LinearLayout form;
    private final Spinner cell;
    private final EnumMap<Option,EditText> fields=new EnumMap<>(Option.class);
    private final TextView error;

    static MapRules load(SharedPreferences prefs) {
        EnumMap<Option,Integer> saved=new EnumMap<>(Option.class);
        for (Option o:Option.values()) saved.put(o,prefs.getInt(PREFIX+o.name(),o.initial));
        try { return new MapRules(saved); }
        catch (IllegalArgumentException invalid) { return MapRules.DEFAULT; }
    }

    static void store(SharedPreferences prefs,MapRules rules) {
        SharedPreferences.Editor edit=prefs.edit();
        for (Option o:Option.values()) edit.putInt(PREFIX+o.name(),rules.get(o));
        edit.apply();
    }

    static void show(MainActivity activity) { new MapSettingsDialog(activity).open(); }

    private MapSettingsDialog(MainActivity a) {
        activity=a;
        form=new LinearLayout(a); form.setOrientation(LinearLayout.VERTICAL);
        form.setPadding(a.dp(20),a.dp(8),a.dp(20),a.dp(8));
        form.setFocusableInTouchMode(true);
        LinearLayout row=row("格子边长");
        cell=new Spinner(a);
        String[] sizes=new String[CELL_CM.length];
        for(int i=0;i<sizes.length;i++) sizes[i]=CELL_CM[i]+" cm";
        cell.setAdapter(new ArrayAdapter<>(a,android.R.layout.simple_spinner_dropdown_item,sizes));
        cell.setContentDescription("格子边长");
        row.addView(cell);
        TextView hint=new TextView(a);
        hint.setText("已有巡逻图随格距换算。判定和权重使用证据分，命中加分，穿过减分。");
        form.addView(hint);
        group("黑白格判定",Option.BLOCK,Option.FREE,Option.BLOCK_CAP,Option.FREE_CAP,Option.BODY);
        group("复核与防抖",Option.SINGLE,Option.BASELINE,Option.COUNT,Option.SPREAD,Option.EDGE);
        group("回波距离分段",Option.NEAR,Option.MID);
        group("障碍命中权重",Option.HIT_NEAR,Option.HIT_MID,Option.HIT_FAR,Option.DETOUR);
        group("通道空闲权重",Option.PASS_NEAR,Option.PASS_MID,Option.PASS_FAR);
        error=new TextView(a);
        error.setTextColor(0xffad321c);
        error.setAccessibilityLiveRegion(View.ACCESSIBILITY_LIVE_REGION_POLITE);
        populate(a.mapRules);
    }

    private LinearLayout row(String label) {
        LinearLayout row=new LinearLayout(activity);
        row.setGravity(Gravity.CENTER_VERTICAL);
        TextView name=new TextView(activity); name.setText(label); name.setTextSize(15);
        row.addView(name,new LinearLayout.LayoutParams(0,-2,1));
        form.addView(row);
        return row;
    }

    private void group(String title,Option... options) {
        TextView heading=new TextView(activity);
        heading.setText(title); heading.setTypeface(null,Typeface.BOLD);
        heading.setPadding(0,activity.dp(14),0,activity.dp(3)); form.addView(heading);
        for (Option o:options) {
            LinearLayout row=row(o.label);
            EditText input=new EditText(activity);
            input.setSingleLine(); input.setSelectAllOnFocus(true); input.setGravity(Gravity.END);
            boolean cm=o.unit.equals("mm");
            input.setInputType(InputType.TYPE_CLASS_NUMBER | (cm ? InputType.TYPE_NUMBER_FLAG_DECIMAL : 0));
            input.setContentDescription(o.label);
            row.addView(input,new LinearLayout.LayoutParams(activity.dp(76),-2));
            TextView unit=new TextView(activity); unit.setText(cm ? "cm" : o.unit);
            row.addView(unit,new LinearLayout.LayoutParams(activity.dp(30),-2));
            fields.put(o,input);
        }
    }

    private void populate(MapRules rules) {
        for(int i=0;i<CELL_CM.length;i++) if(CELL_CM[i]==rules.get(Option.CELL)) cell.setSelection(i);
        for(Option o:fields.keySet()) {
            int scale=o.unit.equals("mm") ? 1 : 0;
            fields.get(o).setText(BigDecimal.valueOf(rules.get(o),scale).stripTrailingZeros().toPlainString());
            fields.get(o).setError(null);
        }
        error.setText("");
    }

    private MapRules read() {
        EnumMap<Option,Integer> values=new EnumMap<>(Option.class);
        values.put(Option.CELL,CELL_CM[cell.getSelectedItemPosition()]);
        for(Option o:fields.keySet()) {
            EditText input=fields.get(o);
            try {
                BigDecimal n=new BigDecimal(input.getText().toString().trim());
                int value=n.movePointRight(o.unit.equals("mm") ? 1 : 0).intValueExact();
                if(value<o.min || value>o.max) throw new ArithmeticException();
                values.put(o,value);
            } catch(NumberFormatException | ArithmeticException ex) {
                input.requestFocus();
                int scale=o.unit.equals("mm") ? 1 : 0;
                String range=BigDecimal.valueOf(o.min,scale).toPlainString()+"–"+BigDecimal.valueOf(o.max,scale).toPlainString();
                input.setError("请输入 "+range+(scale==1 ? " cm，最多一位小数" : " 的整数"));
                throw new IllegalArgumentException("请检查「"+o.label+"」");
            }
        }
        return new MapRules(values);
    }

    private void open() {
        ScrollView scroll=new ScrollView(activity); scroll.addView(form);
        LinearLayout body=new LinearLayout(activity); body.setOrientation(LinearLayout.VERTICAL);
        body.addView(scroll,new LinearLayout.LayoutParams(-1,0,1));
        error.setPadding(activity.dp(16),0,activity.dp(16),0);
        body.addView(error);
        AlertDialog dialog=new AlertDialog.Builder(activity).setTitle("巡逻建图设置")
            .setView(body).setNeutralButton("恢复默认",null)
            .setNegativeButton("取消",null).setPositiveButton("应用",null).create();
        dialog.show();
        dialog.getWindow().setSoftInputMode(WindowManager.LayoutParams.SOFT_INPUT_ADJUST_RESIZE |
            WindowManager.LayoutParams.SOFT_INPUT_STATE_ALWAYS_HIDDEN);
        dialog.getButton(AlertDialog.BUTTON_NEUTRAL).setOnClickListener(v -> populate(MapRules.DEFAULT));
        dialog.getButton(AlertDialog.BUTTON_POSITIVE).setOnClickListener(v -> {
            try {
                MapRules next=read();
                confirmResize(activity,next,()->apply(dialog,next));
            } catch(IllegalArgumentException ex) { error.setText(ex.getMessage()); }
        });
    }

    static void confirmResize(MainActivity activity,MapRules next,Runnable apply) {
        if (!activity.grid.fixed() && next.cellMm()>activity.grid.cellMm) {
            new AlertDialog.Builder(activity).setTitle("合并当前地图的小格？")
                .setMessage("合并时优先保留障碍。再调回小格会沿用合并后的结果，需要重新扫描才能恢复细节。")
                .setNegativeButton("取消",null).setPositiveButton("合并并应用",(d,w)->apply.run()).show();
        } else apply.run();
    }

    private void apply(AlertDialog dialog,MapRules next) {
        if (activity.applyMapRules(next)) {
            dialog.dismiss();
            Toast.makeText(activity,"巡逻建图设置已保存",Toast.LENGTH_SHORT).show();
        }
    }
}
