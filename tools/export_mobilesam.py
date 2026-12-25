# SPDX-License-Identifier: GPL-3.0-or-later
"""export_mobilesam.py DIR : MobileSAM -> DIR/enc.onnx and DIR/dec.onnx, the network of the setup window.
DIR holds mobile_sam.pt and src/MobileSAM-master (https://github.com/ChaoningZhang/MobileSAM). Needs torch, onnx, onnxruntime.
enc: 1x3x1024x1024 RGB 0..255 -> embedding; dec: embedding, points (x,y), labels, earlier mask -> 4 masks 256x256 and their scores"""
import sys,torch,numpy as np; X=sys.argv[1]; sys.path.insert(0,X+'/src/MobileSAM-master'); from mobile_sam import sam_model_registry
s=sam_model_registry['vit_t'](checkpoint=X+'/mobile_sam.pt').eval()
for q in s.parameters(): q.requires_grad_(False)
class Enc(torch.nn.Module):
    def forward(q,x): return s.image_encoder((x-s.pixel_mean[None])/s.pixel_std[None])
class Dec(torch.nn.Module):
    def forward(q,emb,pt,lb,mask,has):
        p=s.prompt_encoder; c=(pt+.5)/1024; e=p.pe_layer._pe_encoding(c); l=lb[...,None]; e=e*(l!=-1)+p.not_a_point_embed.weight*(l==-1)
        for i in range(4): e=e+p.point_embeddings[i].weight*(l==i)
        d=has*p.mask_downscaling(mask)+(1-has)*p.no_mask_embed.weight.reshape(1,-1,1,1); m,iou=s.mask_decoder.predict_masks(image_embeddings=emb,image_pe=p.get_dense_pe(),sparse_prompt_embeddings=e,dense_prompt_embeddings=d); return m,iou
x=torch.rand(1,3,1024,1024)*255
with torch.no_grad():
    e=Enc()(x); a=(e,torch.rand(1,3,2)*1000,torch.tensor([[1.,2.,3.]]),torch.zeros(1,1,256,256),torch.zeros(1)); torch.onnx.export(Enc(),x,X+'/enc.onnx',opset_version=17,input_names=['image'],output_names=['emb']); torch.onnx.export(Dec(),a,X+'/dec.onnx',opset_version=17,input_names=['emb','pt','lb','mask','has'],output_names=['masks','iou'],dynamic_axes={'pt':{1:'n'},'lb':{1:'n'}}); r=Dec()(*a)
import onnxruntime as o; E=o.InferenceSession(X+'/enc.onnx').run(None,{'image':x.numpy()})[0]; print('enc diff',np.abs(E-e.numpy()).max()); D=o.InferenceSession(X+'/dec.onnx').run(None,dict(zip(['emb','pt','lb','mask','has'],[t.numpy() for t in a]))); print('dec diff',np.abs(D[0]-r[0].numpy()).max(),r[0].shape)
