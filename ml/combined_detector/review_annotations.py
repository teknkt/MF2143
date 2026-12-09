#!/usr/bin/env python3
"""Review/correct candidate boxes before allowing a combined training export."""

import json
import tkinter as tk
from tkinter import messagebox

from PIL import Image

from prepare_dataset import CLASSES, REVIEW, ROOT, contact_sheets, voc, write_review


def main():
    payload=json.loads(REVIEW.read_text())
    records=payload["images"]
    window=tk.Tk()
    window.title("Training annotations — verify bucket and pressure plate")
    header=tk.StringVar()
    tk.Label(window,textvariable=header,justify="left",padx=10,pady=8).pack()
    canvas=tk.Canvas(window,width=600,height=600,background="black",highlightthickness=0)
    canvas.pack()
    controls=tk.Frame(window);controls.pack(fill="x",padx=10)
    selected=tk.StringVar(value=CLASSES[0])
    tk.OptionMenu(controls,selected,*CLASSES).pack(side="left")
    excluded=tk.BooleanVar()
    tk.Checkbutton(controls,text="Exclude this image",variable=excluded).pack(side="left")
    status=tk.StringVar()
    tk.Label(window,textvariable=status,justify="left",wraplength=600,padx=10,pady=5).pack()
    tk.Label(window,text="Drag a tight rectangle to replace the box for the selected class.\n"
                         "Plate: enclose the target square, not the blank foreground sheet.\n"
                         "Orange = proposal; green = reviewed. Nothing trains until review is complete.").pack()
    state={"index":next((i for i,r in enumerate(records) if not r["reviewed"]),0),
           "start":None,"scale_x":1,"scale_y":1}

    def show():
        record=records[state["index"]]
        image=Image.open(ROOT/record["source"]).convert("RGB")
        height=round(600*image.height/image.width)
        image=image.resize((600,height),Image.Resampling.NEAREST)
        ppm=f"P6\n600 {height}\n255\n".encode()+image.tobytes()
        photo=tk.PhotoImage(data=ppm,format="PPM")
        canvas.configure(height=height)
        canvas.delete("all");canvas.create_image(0,0,image=photo,anchor="nw")
        canvas.photo=photo
        state["scale_x"]=600/record["width"]
        state["scale_y"]=height/record["height"]
        for obj in record["objects"]:
            x1,y1,x2,y2=obj["bbox"]
            coordinates=(x1*state["scale_x"],y1*state["scale_y"],
                         x2*state["scale_x"],y2*state["scale_y"])
            canvas.create_rectangle(*coordinates,outline="lime" if record["reviewed"] else "orange",width=3)
            canvas.create_text(coordinates[0]+3,max(12,coordinates[1]-10),
                               text=obj["class_name"],fill="yellow",anchor="w")
        selected.set("pressure_plate" if record["scene"]=="pressure_plate" else "basket1")
        excluded.set(record["excluded"])
        reviewed=sum(bool(r["reviewed"]) for r in records)
        header.set(f"Image {state['index']+1}/{len(records)} • Reviewed {reviewed}/{len(records)}\n"
                   f"{record['scene']} • Proposed split: {record['split']}\n"
                   f"{record['source'].split('/')[-1]}")
        status.set(record.get("exclusion_reason","") or
                   ("Already reviewed" if record["reviewed"] else "Check ALL visible targets, then click Approve & next."))

    def persist():
        record=records[state["index"]]
        if record["excluded"]!=excluded.get():
            record["excluded"]=excluded.get();record["reviewed"]=False
        write_review(payload)

    def move(step):
        persist()
        state["index"]=(state["index"]+step)%len(records)
        show()

    def begin(event):
        state["start"]=(event.x,event.y)

    def drag(event):
        if state["start"]:
            canvas.delete("draft")
            canvas.create_rectangle(*state["start"],event.x,event.y,outline="cyan",width=2,tags="draft")

    def finish(event):
        if not state["start"]:
            return
        record=records[state["index"]]
        x,y=state["start"];state["start"]=None
        x1=max(0,min(record["width"],round(min(x,event.x)/state["scale_x"])))
        x2=max(0,min(record["width"],round(max(x,event.x)/state["scale_x"])))
        y1=max(0,min(record["height"],round(min(y,event.y)/state["scale_y"])))
        y2=max(0,min(record["height"],round(max(y,event.y)/state["scale_y"])))
        if x2<=x1 or y2<=y1:
            canvas.delete("draft");return
        record["objects"]=[o for o in record["objects"] if o["class_name"]!=selected.get()]
        record["objects"].append({"class_name":selected.get(),"bbox":[x1,y1,x2,y2]})
        record["reviewed"]=False
        write_review(payload);show()

    def clear():
        record=records[state["index"]]
        record["objects"]=[];record["reviewed"]=False
        write_review(payload);show()

    def approve():
        persist()
        record=records[state["index"]]
        if not record["excluded"]:
            try:
                if record["scene"]!="background" and not record["objects"]:
                    raise ValueError("Draw a box or exclude the image.")
                voc(record,"review.jpg")
            except ValueError as error:
                messagebox.showerror("Annotation not ready",str(error));return
        record["reviewed"]=True
        write_review(payload)
        pending=[i for i,r in enumerate(records) if not r["reviewed"]]
        if pending:
            later=[i for i in pending if i>state["index"]]
            state["index"]=later[0] if later else pending[0]
            show()
        else:
            contact_sheets(payload)
            show()
            messagebox.showinfo("Review complete","All image decisions are saved. Tell the assistant to export and train.")

    buttons=tk.Frame(window);buttons.pack(fill="x",padx=10,pady=8)
    tk.Button(buttons,text="Previous",command=lambda:move(-1)).pack(side="left")
    tk.Button(buttons,text="Next (no approval)",command=lambda:move(1)).pack(side="left")
    tk.Button(buttons,text="Clear boxes",command=clear).pack(side="left")
    tk.Button(buttons,text="Approve & next",command=approve).pack(side="right")
    canvas.bind("<ButtonPress-1>",begin)
    canvas.bind("<B1-Motion>",drag)
    canvas.bind("<ButtonRelease-1>",finish)
    def close():
        persist();contact_sheets(payload);window.destroy()
    window.protocol("WM_DELETE_WINDOW",close)
    show()
    print(f"Annotation review opened: {len(records)} images. Decisions save as you review.",flush=True)
    window.mainloop()


if __name__=="__main__":
    main()
