"""Inference-only reuse of official Pi0 sampling, omitting a masked camera.

The stock LIBERO PI05 input transform always masks right_wrist_0_rgb. The guard
must run after the official transforms, before calling this sampler. No weights,
denoising steps, observed image data, action scale or normalizer are changed.
"""
import einops
import jax
import jax.numpy as jnp
import numpy as np

from openpi.models import model as _model
from openpi.models.pi0 import make_attn_mask

KEYS=('base_0_rgb','left_wrist_0_rgb')


def guard_absent_right(data):
    if set(data['image'])!=set(KEYS+('right_wrist_0_rgb',)):
        raise ValueError('LIBERO three-key source contract changed')
    if np.any(data['image_mask']['right_wrist_0_rgb']):
        raise ValueError('Cannot omit a visible right camera')
    return data


def masked_prefix_same_shape(self,observation):
    tokens=[];masks=[];ar=[];template=None
    for name in observation.images:
        if name=='right_wrist_0_rgb':
            if template is None:raise ValueError('Observed camera must precede masked right camera')
            image_tokens=jnp.zeros_like(template)
        else:
            image_tokens,_=self.PaliGemma.img(observation.images[name],train=False);template=image_tokens
        tokens.append(image_tokens)
        masks.append(einops.repeat(observation.image_masks[name],'b -> b s',s=image_tokens.shape[1]))
        ar+=[False]*image_tokens.shape[1]
    if observation.tokenized_prompt is not None:
        language=self.PaliGemma.llm(observation.tokenized_prompt,method='embed')
        tokens.append(language);masks.append(observation.tokenized_prompt_mask);ar+=[False]*language.shape[1]
    return jnp.concatenate(tokens,axis=1),jnp.concatenate(masks,axis=1),jnp.array(ar)


def sample_keep_masked_tokens(self,rng,observation,*,num_steps=10,noise=None):
    return sample_two_cameras(self,rng,observation,num_steps=num_steps,noise=noise,_keep_masked_tokens=True)


def sample_two_cameras(self,rng,observation,*,num_steps=10,noise=None,_keep_masked_tokens=False):
    # The following sampling equations follow pi0.py::sample_actions. Only the
    # preprocessing key list excludes the completely masked right-camera tokens.
    observation=_model.preprocess_observation(None,observation,train=False,
        image_keys=KEYS+('right_wrist_0_rgb',) if _keep_masked_tokens else KEYS)
    dt=-1.0/num_steps;batch_size=observation.state.shape[0]
    if noise is None:noise=jax.random.normal(rng,(batch_size,self.action_horizon,self.action_dim))
    prefix_tokens,prefix_mask,prefix_ar_mask=(masked_prefix_same_shape(self,observation) if _keep_masked_tokens
                                           else self.embed_prefix(observation))
    prefix_attn_mask=make_attn_mask(prefix_mask,prefix_ar_mask)
    positions=jnp.cumsum(prefix_mask,axis=1)-1
    _,kv_cache=self.PaliGemma.llm([prefix_tokens,None],mask=prefix_attn_mask,positions=positions)
    def step(carry):
        x_t,time=carry
        suffix_tokens,suffix_mask,suffix_ar_mask,adarms_cond=self.embed_suffix(observation,x_t,jnp.broadcast_to(time,batch_size))
        suffix_attn_mask=make_attn_mask(suffix_mask,suffix_ar_mask)
        prefix_attn_mask=einops.repeat(prefix_mask,'b p -> b s p',s=suffix_tokens.shape[1])
        full_attn_mask=jnp.concatenate([prefix_attn_mask,suffix_attn_mask],axis=-1)
        positions=jnp.sum(prefix_mask,axis=-1)[:,None]+jnp.cumsum(suffix_mask,axis=-1)-1
        (_,suffix_out),_=self.PaliGemma.llm([None,suffix_tokens],mask=full_attn_mask,positions=positions,
                                       kv_cache=kv_cache,adarms_cond=[None,adarms_cond])
        v_t=self.action_out_proj(suffix_out[:,-self.action_horizon:])
        return x_t+dt*v_t,time+dt
    def cond(carry):return carry[1]>=-dt/2
    x_0,_=jax.lax.while_loop(cond,step,(noise,1.0))
    return x_0
